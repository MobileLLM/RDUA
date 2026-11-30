# Button colors and sequences（任务套件）

本套件的所有任务仅使用工作空间 `10_two_chambers`，难度为 **easy**。

| 任务 | 标准指令 |
| --- | --- |
| `press_buttons_by_cap_sequence` | 依次按下并释放蓝色、红色、黑色按钮。 |
| `press_red_button` | 按下并释放红色按钮。 |
| `press_red_cable_button` | 按下并释放连接红色线缆的按钮。 |
| `press_black_then_black_cable` | 先按黑色按钮，再按连接黑色线缆的按钮。 |
| `press_middle_button` | 按下位于另外两个按钮之间的按钮。 |

每次按下后必须释放。错误、同时或额外按压会使回合失败，直到重置。线缆目标由组合场景中的线束元数据解析；中间按钮由布局几何确定，也支持旋转布局。
