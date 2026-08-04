#pragma once

/*
 * OLED 显示模块对外接口。
 *
 * 其他文件不需要关心 SSD1306 的 I2C 命令、显存刷新、中文字模等细节，
 * 只需要调用这些函数显示门控状态。
 */

/* 初始化 OLED 屏幕。必须在使用其他显示函数前调用。 */
void oled_display_init(void);

/* 直接显示三行文字，每行会自动居中。当前主要用于待机页和通用提示页。 */
void oled_display_show_message(const char *line1, const char *line2, const char *line3);

/* 运行全亮和全字库测试；只测试 OLED，不会驱动电机。 */
void oled_display_run_self_test(void);

/* 显示门正在动作，例如：左门 / 开门中。 */
void oled_display_show_door_running(const char *door, const char *action);

/* 显示动作成功，例如：双门 / 开门成功 / 限位正常。 */
void oled_display_show_door_ok(const char *door, const char *action);

/* 显示动作失败，例如：右门 / 关门失败 / 限位故障。 */
void oled_display_show_door_fault(const char *door, const char *action);

/* 显示停止状态，用于 stop 指令或动作被中断。 */
void oled_display_show_stopped(void);
