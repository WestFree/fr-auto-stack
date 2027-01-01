"""兼容原站点场景配置入口，使用正式任务包的实现。"""

from fr_auto_stack_task.site_scene import apply_boxes as apply_boxes
from fr_auto_stack_task.site_scene import box_objects as box_objects
from fr_auto_stack_task.site_scene import main

__all__ = ['apply_boxes', 'box_objects', 'main']


if __name__ == '__main__':
    main()
