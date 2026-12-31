/* =====================================================================
 *  alg_LESO_Leg.cpp
 *  ---------------------------------------------------------------------
 *  !! 这个文件故意留空，里面没有任何定义 !!
 *
 *  Class_LESO_Leg 的全部成员函数（Init / Disable / TIM_Adjust_PeriodElapsedCallback
 *  以及所有 inline 接口）都已经实现在 alg_LESO_Leg.h 里，是 header-only 的。
 *
 *  原因：靠 Keil 的 .uvprojx 注册新 .cpp 很容易被工程文件覆盖而漏编，
 *        表现为链接期
 *            L6218E: Undefined symbol Class_LESO_Leg::Init(...)
 *        写成 header-only 就完全不需要动 .uvprojx。
 *
 *  所以：
 *    - 不需要把这个文件加入 Keil 工程；
 *    - 即使它被加入工程，也只会编译出一个空的目标文件，不会重复定义。
 *
 *  如果哪天想把实现搬回 .cpp：
 *    1) 把 alg_LESO_Leg.h 里 "实现部分（全部 inline）" 那一段删掉；
 *    2) 把下面的 #include 换成完整的函数定义；
 *    3) 在 Keil 里手动 Add Existing Files 加入 Algorithm 组，
 *       并且确认工程里确实出现了 alg_LESO_Leg.c（编译输出里能看到）。
 * ===================================================================== */

#include "alg_LESO_Leg.h"

/* 空文件：实现全部在 alg_LESO_Leg.h 中，见上面的说明。 */
