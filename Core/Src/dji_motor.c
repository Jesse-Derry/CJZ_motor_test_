/*
* Change Logs:
* Date            Author          Notes
* 2023-08-23      ChuShicheng     first version
*/
/*#include "rm_config.h"
#include "usr_callback.h"
#include "rm_task.h"
#include "supercap_task.h"*/
#include "dji_motor.h"
#include <string.h>
#include <stdint.h>

/* RT-Thread CAN 报文的最小定义，替掉 rtdevice.h 里的同名结构 */
struct rt_can_msg
{
    uint32_t id;
    uint8_t  ide;
    uint8_t  rtr;
    uint8_t  len;
    uint8_t  data[8];
};

#define RT_CAN_STDID 0U
#define RT_CAN_DTR   0U
/* 总线名，步骤 2 会改成按 hcan 指针判断 */
#define CAN_CHASSIS "can1"
#define CAN_GIMBAL  "can2"

/*#define DBG_TAG   "dji.motor"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>*/

#define DJI_MOTOR_OFFLINE_MS 20U

static CAN_HandleTypeDef *dji_can_lookup(const char *name);
static uint8_t dji_can_send(CAN_HandleTypeDef *can, struct rt_can_msg *msg);

#define DJI_MOTOR_CNT 14             // 默认波特率下，实测挂载电机极限数量
/* 滤波系数设置为1的时候即关闭滤波 */
#define SPEED_SMOOTH_COEF 0.85f      // 最好大于0.85
#define CURRENT_SMOOTH_COEF 0.9f     // 必须大于0.9
#define ECD_ANGLE_COEF_DJI 0.043945f // (360/8192),将编码器值转化为角度制
/*#define constant 1.02f
#define k_rpm 1.453e-07f
#define k_current 1.23e-07f
#define k_Torque 1.99689e-06f
float power__all=0;
uint16_t power_limit_out = 60;
uint16_t power_limit_test = 0;
extern uint8_t powerOverloadFlag;  //超功率标志位*/
static uint8_t idx = 0; // register idx,是该文件的全局电机索引,在注册时使用
/* DJI电机的实例,此处仅保存指针,内存的分配将通过电机实例初始化时通过malloc()进行 */
static dji_motor_object_t *dji_motor_obj[DJI_MOTOR_CNT] = {NULL};
// static rt_device_t chassis_can, gimbal_can;
static CAN_HandleTypeDef *chassis_can = NULL;
static CAN_HandleTypeDef *gimbal_can = NULL;

/* 按总线名取 HAL 句柄；本工程只初始化了 CAN1 */
static CAN_HandleTypeDef *dji_can_lookup(const char *name)
{
    if (name == NULL)
    {
        return NULL;
    }
    if (strcmp(name, CAN_CHASSIS) == 0)
    {
        return &hcan1;
    }
    return NULL;
}

/* 替掉 rt_device_write：把 rt_can_msg 转成 HAL 发送 */
static uint8_t dji_can_send(CAN_HandleTypeDef *can, struct rt_can_msg *msg)
{
    CAN_TxHeaderTypeDef header = {0};
    uint32_t mailbox = 0U;

    if ((can == NULL) || (msg == NULL))
    {
        return 0U;
    }
    header.StdId = (uint32_t)(msg->id & 0x7FFU);
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 8U;
    header.TransmitGlobalTime = DISABLE;

    if (HAL_CAN_AddTxMessage(can, &header, msg->data, &mailbox) != HAL_OK)
    {
        dji_can_tx_fail++;
        return 0U;
    }
    return 1U;
}
// TODO: 0x2ff容易发送失败
/**
 *
 *
 * @brief 由于DJI电机发送以四个一组的形式进行,故对其进行特殊处理,用6个(2can*3group)can_object专门负责发送
 *        该变量将在 dji_motor_control() 中使用,分组在 motor_send_grouping()中进行
 *
 * C610(m2006)/C620(m3508):0x1ff,0x200;
 * GM6020:0x1ff,0x2ff
 * 反馈(rx_id): GM6020: 0x204+id ; C610/C620: 0x200+id
 * can1: [0]:0x1FF,[1]:0x200,[2]:0x2FF
 * can2: [3]:0x1FF,[4]:0x200,[5]:0x2FF
 * [6]: 超电报文，通过chassis_can(CAN1)发送
 */
static struct rt_can_msg send_msg[6] = {
    [0] = {.id = 0x1ff, .ide  = RT_CAN_STDID, .rtr = RT_CAN_DTR, .len  = 0x08, .data = {0}},
    [1] = {.id = 0x200, .ide  = RT_CAN_STDID, .rtr = RT_CAN_DTR, .len  = 0x08, .data = {0}},
    [2] = {.id = 0x2ff, .ide  = RT_CAN_STDID, .rtr = RT_CAN_DTR, .len  = 0x08, .data = {0}},
    [3] = {.id = 0x1ff, .ide  = RT_CAN_STDID, .rtr = RT_CAN_DTR, .len  = 0x08, .data = {0}},
    [4] = {.id = 0x200, .ide  = RT_CAN_STDID, .rtr = RT_CAN_DTR, .len  = 0x08, .data = {0}},
    [5] = {.id = 0x2ff, .ide  = RT_CAN_STDID, .rtr = RT_CAN_DTR, .len  = 0x08, .data = {0}},
    // [6] = {.id = CAN_ID_BUS_TO_SUPERCAP, .ide = RT_CAN_STDID,.rtr = RT_CAN_DTR, .len = 0x08, .data = {0}}, // 超电报文
};

/**
 * @brief 6个用于确认是否有电机注册到sender_assignment中的标志位,防止发送空帧,此变量将在dji_motor_control()使用
 *        flag的初始化在 motor_send_grouping()中进行,012为底盘can,345为云台can
 */
static uint8_t sender_enable_flag[6] = {0};
volatile uint32_t dji_can_tx_fail;
/*/**
 * @brief 更新超电CAN发送帧数据
 * @note  字节顺序必须与超电板接收顺序一致:
 *        d0: Enable, d1: Charge, d2: PowerLimit, d3: ChargePower
 #1#
void dji_supercap_update_frame(uint8_t d0, uint8_t d1, uint8_t d2, uint8_t d3,
                               uint8_t d4, uint8_t d5, uint8_t d6, uint8_t d7)
{
    rt_base_t level = rt_hw_interrupt_disable();   // 进入临界区
    send_msg[6].data[0] = d0;
    send_msg[6].data[1] = d1;
    send_msg[6].data[2] = d2;
    send_msg[6].data[3] = d3;
    send_msg[6].data[4] = d4;
    send_msg[6].data[5] = d5;
    send_msg[6].data[6] = d6;
    send_msg[6].data[7] = d7;
    sender_enable_flag[6] = 1;
    rt_hw_interrupt_enable(level);                // 退出临界区
}*/

/**
 * @brief 根据电调/拨码开关上的ID,根据说明书的默认id分配方式计算发送ID和接收ID,
 *        并对电机进行分组以便处理多电机控制命令
 */
static void motor_send_grouping(dji_motor_object_t *motor, motor_config_t *config)
{
    uint8_t motor_id = 0;    // 电机实际ID，如1,2,3,4
    uint8_t motor_send_num = 0;
    uint8_t motor_group = 0;
    /*/* 用于判断can设备名称是否相同 #1#
    static const char *can_chassis = CAN_CHASSIS;
    static const char *can_gimbal = CAN_GIMBAL;*/

    switch (motor->motor_type)
    {
        case M2006:
        case M3508:
            motor_id = motor->rx_id - 0x200; // 下标从零开始,先减一方便赋值
            if (motor_id <= 4) // 根据ID分组
            {
                motor_send_num = motor_id - 1;
                motor_group = (strcmp(config->can_name, CAN_CHASSIS) != 0) ? 4 : 1;
            }
            else
            {
                motor_send_num = motor_id - 5;
                motor_group = (strcmp(config->can_name, CAN_CHASSIS) != 0) ? 3 : 0;
            }

            // 计算接收id并设置分组发送id
            sender_enable_flag[motor_group] = 1; // 设置发送标志位,防止发送空帧
            motor->message_num = motor_send_num;
            motor->send_group = motor_group;

            // 检查是否发生id冲突
            for (size_t i = 0; i < idx; ++i)
            {
                if ((dji_motor_obj[i]->can_dev == motor->can_dev) && (dji_motor_obj[i]->rx_id == config->rx_id))
                {
                    // LOG_E("ID crash. Check in debug mode, add dji_motor_obj to watch to get more information.");
                    while (1) {}// 6020的id 1-4和2006/3508的id 5-8会发生冲突(若有注册,即1!5,2!6,3!7,4!8)
                            // LOG_E("id [%d], can_bus [%s]", config->rx_id, config->can_name);
                }
            }
            break;

        case GM6020:
            motor_id = motor->rx_id - 0x204; // 下标从零开始,先减一方便赋值
            if (motor_id <= 4)
            {
                motor_send_num = motor_id - 1;
                motor_group = (strcmp(config->can_name, CAN_CHASSIS) != 0) ? 3 : 0;
            }
            else
            {
                motor_send_num = motor_id - 5;
                motor_group = (strcmp(config->can_name, CAN_CHASSIS) != 0) ? 5 : 2;
            }

            sender_enable_flag[motor_group] = 1; // 只要有电机注册到这个分组,置为1;在发送函数中会通过此标志判断是否有电机注册
            motor->message_num = motor_send_num;
            motor->send_group = motor_group;

            for (size_t i = 0; i < idx; ++i)
            {
                if ((dji_motor_obj[i]->can_dev == motor->can_dev) && (dji_motor_obj[i]->rx_id == config->rx_id))
                {
                    // LOG_E("ID crash. Check in debug mode, add dji_motor_obj to watch to get more information.");
                    while (1) {}// 6020的id 1-4和2006/3508的id 5-8会发生冲突(若有注册,即1!5,2!6,3!7,4!8)
                            // LOG_E("id [%d], can_bus [%s]", config->rx_id, config->can_name);
                }
            }
            break;

        default: // other motors should not be registered here
            while (1) {}
                    // LOG_E("You must not register other motors using the API of DJI motor."); // 其他电机不应该在这里注册
    }
}

/**
 * @brief 根据返回的can_object对反馈报文进行解析
 *
 * @param object 收到数据的object,通过遍历与所有电机进行对比以选择正确的实例
 */
static void decode_dji_motor(dji_motor_object_t *motor, uint8_t *data)
{
    uint8_t *rxbuff = data;
    dji_motor_measure_t *measure = &motor->measure; // measure要多次使用,保存指针减小访存开销

    // rt_timer_start(motor->timer);  // 判定电机未离线，重置电机定时器
    motor->last_rx_ms = HAL_GetTick();
    motor->online = 1U;

    // 解析数据并对电流和速度进行滤波,电机的反馈报文具体格式见电机说明手册
    measure->last_ecd = measure->ecd;
    measure->ecd = ((uint16_t)rxbuff[0]) << 8 | rxbuff[1];
    measure->angle_single_round = ECD_ANGLE_COEF_DJI * (float)measure->ecd;
    measure->speed_rpm = (1.0f - SPEED_SMOOTH_COEF) * measure->speed_rpm + SPEED_SMOOTH_COEF * (float)((int16_t)(rxbuff[2] << 8 | rxbuff[3]));
    measure->speed_aps = (1.0f - SPEED_SMOOTH_COEF) * measure->speed_aps +
                         RPM_2_ANGLE_PER_SEC * SPEED_SMOOTH_COEF * (float)((int16_t)(rxbuff[2] << 8 | rxbuff[3]));
    measure->real_current = (1.0f - CURRENT_SMOOTH_COEF) * measure->real_current +
                            CURRENT_SMOOTH_COEF * (float)((int16_t)(rxbuff[4] << 8 | rxbuff[5]));
    measure->temperature = rxbuff[6];
    measure->speed_rad = measure->speed_rpm * 0.10472f;  //转子转速rad /s

    // 多圈角度计算,前提是假设两次采样间电机转过的角度小于180°,自己画个图就清楚计算过程了
    if (measure->ecd - measure->last_ecd > 4096)
        measure->total_round--;
    else if (measure->ecd - measure->last_ecd < -4096)
        measure->total_round++;
    measure->total_angle = measure->total_round * 360 + measure->angle_single_round;
}

/*/**
 * @brief 电机定时器超时回调函数
 * @param motor_ptr
 #1#
static void motor_lost_callback(void *motor_ptr)
{
    dji_motor_object_t *motor = (dji_motor_object_t *)motor_ptr;
//     dji_motor_relax(motor);
    LOG_W("[dji_motor] Motor lost, can bus [%s] , id 0x[%x]", motor->can_dev->parent.name, motor->rx_id);
}*/

/**
 * @brief 电机反馈报文接收回调函数,该函数被can_rx_call调用
 *
 * @param dev 接收到报文的CAN设备
 * @param id 接收到的报文的id
 * @param data 接收到的报文的数据
 */
/*void dji_motot_rx_callback(rt_device_t dev, uint32_t id, uint8_t *data){
    // 找到对应的实例后再调用decode_dji_motor进行解析
    for (size_t i = 0; i < idx; ++i)
    {
        if (dji_motor_obj[i]->can_dev == dev && dji_motor_obj[i]->rx_id == id)
        {
            decode_dji_motor(dji_motor_obj[i], data);
        }
    }
}*/
void dji_motot_rx_callback(CAN_HandleTypeDef *can, uint32_t id, uint8_t *data)
{
    // 1. 按 CAN 句柄 + rx_id 找到对应实例
    for (size_t i = 0; i < idx; ++i)
    {
        if ((dji_motor_obj[i]->can_dev == can) && (dji_motor_obj[i]->rx_id == id))
        {
            decode_dji_motor(dji_motor_obj[i], data);
        }
    }
}

void dji_motor_relax(dji_motor_object_t *motor)
{
    motor->stop_flag = MOTOR_STOP;
}

void dji_motor_enable(dji_motor_object_t *motor)
{
    motor->stop_flag = MOTOR_ENALBED;
}

/*// 运算所有电机实例的控制器,发送控制报文
void dji_motor_control()
{
// #ifdef BSP_USING_DEFAULT_MODE
    dji_motor_object_t *motor;
    dji_motor_measure_t measure;
    uint8_t group, num; // 电机组号和组内编号
    int16_t set = 0; // 电机控制器计算得到的输出值
    uint8_t size = 0;

    // 遍历所有电机实例,运行控制算法并填入报文
    for (size_t i = 0; i < idx; ++i)
    {
        motor = dji_motor_obj[i];
        measure = motor->measure;

        set = motor->control(measure); // 调用对接的电机控制器计算

        // 分组填入发送数据
        group = motor->send_group;
        num = motor->message_num;
        send_msg[group].data[2 * num] = (uint8_t)(set >> 8);
        send_msg[group].data[2 * num + 1] = (uint8_t)(set & 0x00ff);

        // 若该电机处于停止状态,直接将buff置零
        if (motor->stop_flag == MOTOR_STOP)
            rt_memset(send_msg[group].data + 2 * num, 0, 2 * sizeof(rt_uint8_t));
    }

    // 遍历flag,检查是否要发送这一帧报文
    for (size_t i = 0; i < 6; ++i)
    {
        if (sender_enable_flag[i])
        {
            if(i < 3){
                size = rt_device_write(chassis_can, 0, &send_msg[i], sizeof(send_msg[i]));
            }
            else{
                size = rt_device_write(gimbal_can, 0, &send_msg[i], sizeof(send_msg[i]));
            }
            if (size == 0)
            {
                LOG_W("can dev write data failed!");
            }
        }
    }
// #endif
/*#ifdef BSP_USING_POWER_LIMIT
    dji_motor_object_t *motor;
    dji_motor_measure_t measure;
    uint8_t group, num; // 电机组号和组内编号
    int16_t set = 0; // 电机控制器计算得到的输出值
    int16_t  motor_current_set[4]={0}; // 底盘电机控制器计算得到的控制参数
    uint8_t size = 0;
    uint8_t id;
    uint8_t group1[4]={0},num1[4]={0};
    // 遍历所有电机实例,运行控制算法并填入报文
    for (size_t i = 0; i < idx; ++i)
    {
        motor = dji_motor_obj[i];
        measure = motor->measure;
        //当电机为底盘电机，即挂载在can1总线且为3508电机，使用底盘功率限制，其余正常填入报文
        if ((motor->motor_type==M3508)&&(motor->can_dev == chassis_can))
        {
            switch (motor->rx_id)
            {
                case 0x201:
                case 0x202:
                case 0x203:
                case 0x204:
                {
                    int index = motor->rx_id - 0x201; // 计算索引0-3
                     if(powerOverloadFlag == 1)//超过功率，发送计算出来的转子电流目标值   //由于调用特殊性,目前先这样改,防止多次无用调用pid，i的累加导致误差
                     {
                         motor_current_set[index] = (int16_t)PowerCtrl_Info.Output[index];
                     }
                     else
                     {
                          motor_current_set[index] = motor->control(measure); // 调用对接的电机控制器计算
                     }
                    LIMIT_MIN_MAX(motor_current_set[index], -7000, 7000);//限幅
                   // motor_current_set[index] = motor->control(measure); // 调用对接的电机控制器计算
                    group1[index] = motor->send_group;
                    num1[index] = motor->message_num;
                    for (int j = 0; j < 4; ++j)
                    {
                        send_msg[group1[j]].data[2 * num1[j]] = (uint8_t) (motor_current_set[j] >> 8);
                        send_msg[group1[j]].data[2 * num1[j] + 1] = (uint8_t) (motor_current_set[j] & 0x00ff);
                    }
                    if (motor->stop_flag == MOTOR_STOP)
                    {
                        for (int j = 0; j < 4; ++j)
                        {
                            rt_memset(send_msg[group1[j]].data + 2 * num1[j], 0, 2 * sizeof(rt_uint8_t));
                        }
                    }
                }
                break;
            }
        }
        else
        {
            set = motor->control(measure); // 调用对接的电机控制器计算
            // 分组填入发送数据
            group = motor->send_group;
            num = motor->message_num;
            send_msg[group].data[2 * num] = (uint8_t) (set >> 8);
            send_msg[group].data[2 * num + 1] = (uint8_t) (set & 0x00ff);
            // 若该电机处于停止状态,直接将buff置零
            if (motor->stop_flag == MOTOR_STOP)
                rt_memset(send_msg[group].data + 2 * num, 0, 2 * sizeof(rt_uint8_t));
        }
    }
    // 遍历flag,检查是否要发送这一帧报文
    for (size_t i = 0; i < 6; ++i)
    {
        if (sender_enable_flag[i])
        {
            if(i < 3)
            {
                size = rt_device_write(chassis_can, 0, &send_msg[i], sizeof(send_msg[i]));
            }
            else
            {
                size = rt_device_write(gimbal_can, 0, &send_msg[i], sizeof(send_msg[i]));
            }
            if (size == 0)
            {
                LOG_W("can dev write data failed!");
            }
        }
    }
#endif#1#
}*/
void dji_motor_control(void)
{
    dji_motor_object_t *motor;
    dji_motor_measure_t measure;
    uint8_t group, num;
    int16_t set = 0;
    uint32_t now = HAL_GetTick();

    // 1. 遍历实例，算控制量并填帧
    for (size_t i = 0; i < idx; ++i)
    {
        motor = dji_motor_obj[i];
        measure = motor->measure;

        // 1.1 20 ms 没收到反馈判离线
        motor->online = (uint32_t)(now - motor->last_rx_ms) < DJI_MOTOR_OFFLINE_MS ? 1U : 0U;

        set = motor->control(measure);

        group = motor->send_group;
        num = motor->message_num;
        send_msg[group].data[2 * num] = (uint8_t)(set >> 8);
        send_msg[group].data[2 * num + 1] = (uint8_t)(set & 0x00ff);

        // 1.2 停机状态把该槽位清零
        if (motor->stop_flag == MOTOR_STOP)
        {
            memset(send_msg[group].data + 2 * num, 0, 2);
        }
    }

    // 2. 有电机注册的分组才发
    for (size_t i = 0; i < 6; ++i)
    {
        if (sender_enable_flag[i])
        {
            if (i < 3)
            {
                (void)dji_can_send(chassis_can, &send_msg[i]);
            }
            else
            {
                (void)dji_can_send(gimbal_can, &send_msg[i]);
            }
        }
    }
}


/**
 * @brief 电机初始化,返回一个电机实例
 * @param config 电机配置
 * @return dji_motor_object_t* 电机实例指针
 */
/*dji_motor_object_t *dji_motor_register(motor_config_t *config, void *control)
{
    dji_motor_object_t *object = (dji_motor_object_t *)rt_malloc(sizeof(dji_motor_object_t));
    rt_memset(object, 0, sizeof(dji_motor_object_t));

    // 对接用户配置的 motor_config
    object->motor_type = config->motor_type;                         // 6020 or 2006 or 3508
    object->rx_id = config->rx_id;                                   // 电机接收报文的ID
    object->control = control;                                       // 电机控制器执行

    chassis_can = rt_device_find(CAN_CHASSIS);
    gimbal_can = rt_device_find(CAN_GIMBAL);
    /* 查找 CAN 设备 #1#
    object->can_dev = rt_device_find(config->can_name);

    // 电机分组,因为至多4个电机可以共用一帧CAN控制报文
    motor_send_grouping(object, config);

    // 电机离线检测定时器相关
    object->timer = rt_timer_create("dji_motor",
                                    motor_lost_callback,
                                    object, 20,
                                    RT_TIMER_FLAG_PERIODIC);
    rt_timer_start(object->timer);

    dji_motor_enable(object);
    dji_motor_obj[idx++] = object;
    return object;
}*/
dji_motor_object_t *dji_motor_register(motor_config_t *config, void *control)
{
    static dji_motor_object_t motor_pool[DJI_MOTOR_CNT];
    dji_motor_object_t *object;

    // 1. 数量上限
    if ((config == NULL) || (idx >= DJI_MOTOR_CNT))
    {
        return NULL;
    }

    // 2. 从静态池取一个，替掉 rt_malloc
    object = &motor_pool[idx];
    memset(object, 0, sizeof(*object));

    // 3. 对接用户配置
    object->motor_type = config->motor_type;
    object->rx_id = config->rx_id;
    object->control = control;

    // 4. 找 CAN 句柄，替掉 rt_device_find
    chassis_can = dji_can_lookup(CAN_CHASSIS);
    gimbal_can = dji_can_lookup(CAN_GIMBAL);
    object->can_dev = dji_can_lookup(config->can_name);
    if (object->can_dev == NULL)
    {
        return NULL;
    }

    // 5. 分组，至多 4 个电机共用一帧
    motor_send_grouping(object, config);

    // 6. 离线监控初始化，替掉 rt_timer
    object->last_rx_ms = HAL_GetTick();
    object->online = 0U;

    dji_motor_enable(object);
    dji_motor_obj[idx++] = object;
    return object;
}