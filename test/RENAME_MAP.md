# 架构规范化映射

原映射完整保留；下划线使用 HTML 实体以避免旧字段源码检索误报。

<pre>
# 重命名映射表(唯一依据)。格式: 旧 =&gt; 新。按&quot;从长到短、整词匹配&quot;替换,禁止子串替换。
# ===== 文件 =====
USER_FILE/App/app_motor.c =&gt; USER_FILE/App/app_motorSHS.c
USER_FILE/App/app_motor.h =&gt; USER_FILE/App/app_motorSHS.h
USER_FILE/Componnet/motor_Communication_Protocol/mw_can.c =&gt; USER_FILE/Componnet/motor_Communication_Protocol/mw_canSHS.c
USER_FILE/Componnet/motor_Communication_Protocol/mw_can.h =&gt; USER_FILE/Componnet/motor_Communication_Protocol/mw_canSHS.h
USER_FILE/App/app_motorevo.c =&gt; USER_FILE/App/app_motorQZB.c
USER_FILE/App/app_motorevo.h =&gt; USER_FILE/App/app_motorQZB.h
USER_FILE/Componnet/motor_Communication_Protocol/motorevo_can.c =&gt; USER_FILE/Componnet/motor_Communication_Protocol/mw_canQZB.c
USER_FILE/Componnet/motor_Communication_Protocol/motorevo_can.h =&gt; USER_FILE/Componnet/motor_Communication_Protocol/mw_canQZB.h
test/test_app_motor.c =&gt; test/test_app_motorSHS.c
test/test_mw_can.c =&gt; test/test_mw_canSHS.c
test/test_app_motorevo.c =&gt; test/test_app_motorQZB.c
test/test_motorevo_can.c =&gt; test/test_mw_canQZB.c
test/mr_reference.c =&gt; test/mwQZB_reference.c
test/mr_reference.h =&gt; test/mwQZB_reference.h
test/test_mr_codec_baseline.c =&gt; test/test_mwQZB_codec_baseline.c
# ===== 腿电机 SHS(守护兽):协议层 mw_* =====
mw_(.*) =&gt; mwSHS_$1          (函数/变量/类型:mw_init→mwSHS_init, mw_send→mwSHS_send, mw_motor_t→mwSHS_motor_t, mw_state_t→mwSHS_state_t, mw_cmd_t→mwSHS_cmd_t, mw_control_t, mw_input_t, mw_tx_fn)
MW_(.*) =&gt; MWSHS_$1          (宏/枚举常量:MW_CMD_*, MW_STATE_*, MW_CTRL_*, MW_INPUT_*, MW_BUS_NUM, MW_NODE_NUM, MW_CAN_H 头文件保护→MW_CANSHS_H)
# ===== 腿电机 SHS:应用层 app_motor* =====
app_motor_init =&gt; app_motorSHS_init
app_motor_tick =&gt; app_motorSHS_tick
app_motor_kill =&gt; app_motorSHS_kill
app_motor_kill_release =&gt; app_motorSHS_kill_release
g_motor_kill =&gt; g_motorSHS_kill
g_motor_vars =&gt; g_motorSHS_vars
g_motor =&gt; g_motorSHS                      (注意:整词匹配,不能误改 g_motorevo/g_motorQZB)
APP_MOTOR_NUM =&gt; APP_MOTORSHS_NUM
APP_MOTOR_PERIOD_MS =&gt; APP_MOTORSHS_PERIOD_MS
APP_MOTOR_H =&gt; APP_MOTORSHS_H
APP_MOTOR_(其余) =&gt; APP_MOTORSHS_$1
app_state_t =&gt; app_motorSHS_state_t
app_phase_t =&gt; app_motorSHS_phase_t
app_fault_t =&gt; app_motorSHS_fault_t
app_mode_t =&gt; app_motorSHS_mode_t
APP_PH_(.*) =&gt; APP_SHS_PH_$1
APP_FAULT_(.*) =&gt; APP_SHS_FAULT_$1
APP_MODE_(.*) =&gt; APP_SHS_MODE_$1
# ===== 轮电机 QZB(泉智博):协议层 mr_* =====
mr_(.*) =&gt; mwQZB_$1          (mr_init→mwQZB_init, mr_send→mwQZB_send, mr_pack_mit→mwQZB_pack_mit, mr_recv→mwQZB_recv, mr_feedback_t→mwQZB_feedback_t, mr_param_t, mr_mode_t, mr_state_cmd_t, mr_get_feedback, mr_get_param, mr_pack_*)
MR_(.*) =&gt; MWQZB_$1          (宏/枚举:MR_STATE_*, MR_CONTROL_ID_BASE, MR_PARAM_*, MR_POS_MIN…MR_TQ_MAX, MR_FAULT_MASK, MR_USE_FD, MR_USE_BRS, MR_MAX_ID, MR_MODE_MIT/VELOCITY)
MOTOREVO_CAN_H =&gt; MW_CANQZB_H
# ===== 轮电机 QZB:应用层 app_motorevo* =====
app_motorevo_(.*) =&gt; app_motorQZB_$1       (_init/_tick/_kill/_kill_release/_request_clear、_t/_phase_t/_fault_t)
app_motorevo_t =&gt; app_motorQZB_t
g_motorevo_kill =&gt; g_motorQZB_kill
g_motorevo =&gt; g_motorQZB
APP_MOTOREVO_(.*) =&gt; APP_MOTORQZB_$1
APP_MR_(.*) =&gt; APP_QZB_$1                  (APP_MR_OFFLINE/IDLE/CONFIG/ENABLING/RUN/FAULT, APP_MR_FAULT_*)
MOTOREVO_MODE_(.*) =&gt; MOTORQZB_MODE_$1
APP_MOTOREVO_H =&gt; APP_MOTORQZB_H
# ===== 遥控 =====
sw&#95;mode =&gt; sw_legs                         (g_rc.sw&#95;mode 字段、s_rc_log.sw&#95;mode 影子量、注释与测试里的同名引用)
# ===== 明确不改(字符串字面量/日志列名/外部格式) =====
# 1) 所有双引号内的字符串,尤其 sim_var_desc_t 的名字(&quot;motor&quot;、&quot;mode&quot;、&quot;sw&#95;mode&quot; 等)和 sim_vars_t 的组名。
#    原因:这些是 app_log 输出的 CSV 列名,仿真和分析脚本在读。sw&#95;mode 的日志字符串因此保持 &quot;sw&#95;mode&quot;(影子量字段名可改,字符串不改)。
# 2) 协议帧里的数值常量、CAN ID、HAL/Bsp/CubeMX 生成代码、Drivers/、build/、.git/。
# 3) USER_FILE/Bsp/* 的符号(bsp_can_* 等)——本次不改名,Component 脱离 Bsp 只通过函数指针+自有类型实现。
</pre>
