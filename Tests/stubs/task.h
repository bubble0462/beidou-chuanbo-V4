/* Tests/stubs/task.h —— host 单测桩：临界区宏。
 * 单线程 host 测试无需真正屏蔽中断，置为空操作。
 * 注意：单线程测试无法捕获真正的 TOCTOU 竞态，该类 bug 靠代码审查 + 真机压力测试防护。 */
#pragma once
#define taskENTER_CRITICAL()
#define taskEXIT_CRITICAL()
