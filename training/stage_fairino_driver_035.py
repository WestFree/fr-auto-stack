"""在独立源码副本上给已核对的 Fairino 驱动接入同 RPC 的 Tool DO。"""

import argparse
from pathlib import Path
import shutil


HEADER_PATH = Path('include/fairino_hardware/fairino_hardware_interface.hpp')
SOURCE_PATH = Path('src/fairino_hardware_interface.cpp')
INCLUDE = '#include "libfairino/include/robot.h"'
ROBOT = '  std::unique_ptr<FRRobot> _ptr_robot;'
START_SUCCESS = (
    '        RCLCPP_INFO(rclcpp::get_logger("FairinoHardwareInterface"), "机械臂硬件启动成功!");'
)
STOP_SIGNATURE = (
    'FairinoHardwareInterface::on_deactivate(const rclcpp_lifecycle::State& previous_state)\n{'
)
READ_SIGNATURE = (
    'FairinoHardwareInterface::read(const rclcpp::Time& time,const rclcpp::Duration& period)\n{'
)
WRITE_SIGNATURE = (
    'FairinoHardwareInterface::write(const rclcpp::Time& time,const rclcpp::Duration& period)\n{'
)
RESET_ON_START = 'errno_t rc_clr = _ptr_robot->ResetAllError();'
START_GUARD = '''ROBOT_STATE_PKG initial_state{};
    const auto rc_clr = _ptr_robot->GetRobotRealTimeState(&initial_state);
    if (rc_clr != 0 || initial_state.main_code != 0 || initial_state.sub_code != 0 ||
        initial_state.EmergencyStop || initial_state.collisionState ||
        initial_state.motion_done != 1 || initial_state.program_state != 1) {
        RCLCPP_ERROR(rclcpp::get_logger("FairinoHardwareInterface"),
                     "Controller not healthy and stationary; activation refused");
        _ptr_robot->CloseRPC();
        return hardware_interface::CallbackReturn::ERROR;
    }'''
ACTIVE_STATE_CHECK = '''
    const int state_code = _ptr_robot->GetRobotRealTimeState(&_pkg);
    if (rc_mode != 0 || rc_en != 0 || rc_drag != 0 || rc_servo != 0 ||
        state_code != 0 || _mc != 0 || _sc != 0 || _pkg.EmergencyStop ||
        _pkg.collisionState || _pkg.rbtEnableState != 1 || _pkg.robot_mode != 0) {
        _ptr_robot->StopMotion();
        _ptr_robot->ServoMoveEnd();
        _ptr_robot->CloseRPC();
        return hardware_interface::CallbackReturn::ERROR;
    }
    _bottle_frame_count = _pkg.frame_cnt;
    _bottle_frame_time = std::chrono::steady_clock::now();
'''

START_TOOL_SERVICE = '''        const auto tool_service = info_.hardware_parameters.find("bottle_tool_do_service");
        if (tool_service != info_.hardware_parameters.end()) {
            try {
                _bottle_tool_do = std::make_unique<BottleToolDoBridge>(
                    tool_service->second, [this](int channel, int value) {
                        std::unique_lock<std::timed_mutex> lock(
                            _bottle_sdk_mutex, std::defer_lock);
                        if (!lock.try_lock_for(std::chrono::milliseconds(100)) || !_ptr_robot) {
                            return -1;
                        }
                        if (value != 0) {
                            ROBOT_STATE_PKG state{};
                            const int state_code = _ptr_robot->GetRobotRealTimeState(&state);
                            if (state_code != 0 || state.EmergencyStop ||
                                state.collisionState || state.main_code ||
                                state.sub_code || state.rbtEnableState != 1 ||
                                state.robot_mode != 0) {
                                RCLCPP_ERROR(
                                    rclcpp::get_logger("FairinoHardwareInterface"),
                                    "Tool DO refused: state_code=%d main=%d sub=%d estop=%d "
                                    "collision=%d enabled=%d mode=%d robot_state=%d motion_done=%d",
                                    state_code, state.main_code, state.sub_code,
                                    state.EmergencyStop, state.collisionState,
                                    state.rbtEnableState, state.robot_mode,
                                    state.robot_state, state.motion_done);
                                return -1;
                            }
                        }
                        const int tool_rc = _ptr_robot->SetToolDO(channel, value, 0, 0);
                        if (tool_rc != 0) {
                            RCLCPP_ERROR(
                                rclcpp::get_logger("FairinoHardwareInterface"),
                                "SetToolDO(%d,%d) failed: %d", channel, value, tool_rc);
                        }
                        return tool_rc;
                    }, [this](std::uint8_t & outputs) {
                        std::unique_lock<std::timed_mutex> lock(
                            _bottle_sdk_mutex, std::defer_lock);
                        if (!lock.try_lock_for(std::chrono::milliseconds(100)) || !_ptr_robot) {
                            return -1;
                        }
                        return _ptr_robot->GetToolDO(&outputs);
                    });
            } catch (const std::exception & error) {
                RCLCPP_ERROR(rclcpp::get_logger("FairinoHardwareInterface"),
                             "Tool DO service initialization failed: %s", error.what());
                _ptr_robot->ServoMoveEnd();
                _ptr_robot->StopMotion();
                _ptr_robot->CloseRPC();
                _ptr_robot.reset();
                return hardware_interface::CallbackReturn::ERROR;
            }
        }
'''
SDK_LOCK = '''
    const std::lock_guard<std::timed_mutex> bottle_lock(_bottle_sdk_mutex);
    if (!_ptr_robot) {
        return hardware_interface::return_type::ERROR;
    }
'''
MONITOR_STATE = '''
    ROBOT_STATE_PKG state{};
    if (_ptr_robot->GetRobotRealTimeState(&state) != 0 || state.main_code ||
        state.sub_code || state.EmergencyStop || state.collisionState ||
        state.rbtEnableState != 1 || state.robot_mode != 0) {
        _ptr_robot->StopMotion();
        return hardware_interface::return_type::ERROR;
    }
    const auto now = std::chrono::steady_clock::now();
    if (state.frame_cnt != _bottle_frame_count) {
        _bottle_frame_count = state.frame_cnt;
        _bottle_frame_time = now;
    } else if (now - _bottle_frame_time > std::chrono::milliseconds(250)) {
        RCLCPP_ERROR(rclcpp::get_logger("FairinoHardwareInterface"),
                     "Controller feedback stalled");
        _ptr_robot->StopMotion();
        return hardware_interface::return_type::ERROR;
    }
'''


def replace_once(source, anchor, replacement):
    """遇到与本地已核对版本不同的驱动时停止，避免误改厂商代码。"""
    if source.count(anchor) != 1:
        raise ValueError(f'驱动版本与适配模板不匹配：{anchor}')
    return source.replace(anchor, replacement, 1)


def stage(source, output):
    """保留原驱动，只在新目录生成可构建的带工具服务副本。"""
    source, output = source.resolve(), output.resolve()
    if output.exists() or output.is_relative_to(source):
        raise ValueError('输出必须是源目录以外的未创建目录')
    header = (source / HEADER_PATH).read_text(encoding='utf-8')
    driver = (source / SOURCE_PATH).read_text(encoding='utf-8')
    header = replace_once(
        header, INCLUDE, INCLUDE + '\n#include <mutex>\n#include "bottle_tool_do_bridge.hpp"',
    )
    header = replace_once(
        header, ROBOT, ROBOT + '\n  std::timed_mutex _bottle_sdk_mutex;'
        '\n  std::uint8_t _bottle_frame_count{0};'
        '\n  std::chrono::steady_clock::time_point _bottle_frame_time{};'
        '\n  std::unique_ptr<BottleToolDoBridge> _bottle_tool_do;',
    )
    driver = replace_once(driver, START_SUCCESS, START_TOOL_SERVICE + START_SUCCESS)
    driver = replace_once(driver, RESET_ON_START, START_GUARD)
    driver = replace_once(driver, '"ResetAllError 返回: %d"', '"Initial state status: %d"')
    state_read = 'ROBOT_STATE_PKG _pkg;\n    _ptr_robot->GetRobotRealTimeState(&_pkg);'
    driver = replace_once(driver, state_read, 'ROBOT_STATE_PKG _pkg{};' + ACTIVE_STATE_CHECK)
    driver = replace_once(driver, '_jnt_position_command[j] = jntpos.jPos[j]/180.0*M_PI;',
                          '_jnt_position_command[j] = jntpos.jPos[j]/180.0*M_PI;\n'
                          '            _jnt_position_state[j] = _jnt_position_command[j];')
    driver = replace_once(
        driver, STOP_SIGNATURE, STOP_SIGNATURE + '\n    _bottle_tool_do.reset();',
    )
    driver = replace_once(driver, READ_SIGNATURE, READ_SIGNATURE + SDK_LOCK + MONITOR_STATE)
    driver = replace_once(driver, WRITE_SIGNATURE, WRITE_SIGNATURE + SDK_LOCK)
    shutil.copytree(source, output, symlinks=True)
    (output / HEADER_PATH).write_text(header, encoding='utf-8')
    (output / SOURCE_PATH).write_text(driver, encoding='utf-8')
    shutil.copyfile(
        Path(__file__).with_name('fairino_tool_do_bridge.hpp'),
        output / HEADER_PATH.with_name('bottle_tool_do_bridge.hpp'),
    )


def main():
    """复制后生成驱动补充代码，本脚本无需连接机械臂。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('driver_source', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    stage(args.driver_source, args.output)
    print(args.output)


if __name__ == '__main__':
    main()
