

/*-------加载各种库文件-------*/
#include <Wire.h>    //I2C通信库，单片机与陀螺仪通信
#include <MPU6050.h> //MPU6050的库文件
#include <Arduino.h>

/*-------预定义Arduino与各模块连接的引脚-------*/
#define SDA_Pin PB7                          // 定义陀螺仪SDA针脚库默认b7
#define SCL_Pin PB6                          // 定义陀螺仪SCL针脚库默认b6
#define Left_PWMA PB8                        // 定义左轮TB6612引脚PWMA
#define Left_AIN1 PB10                       // 定义左轮TB6612引脚A1
#define Left_AIN2 PB11                       // 定义左轮TB6612引脚A2
#define Right_PWMB PB9                       // 定义右轮TB6612引脚PWMB
#define Right_BIN1 PB13                      // 定义右轮TB6612引脚B1
#define Right_BIN2 PB12                      // 定义右轮TB6612引脚B2
#define Stby_Pin PB14                        // 定义TB6612引脚STBY
#define LStar_PWM 15                         // 测试出左电机起转PWM补偿值
#define RStar_PWM 12                         // 测试出右电机起转PWM补偿值
#define Drive_ANG 1                      // 定义小车前进后退角度数值，数值越大冲的越快
/*-------实例化蓝牙串口和陀螺仪模块-------*/ // 初始化软通信串口RX, TX,对应蓝牙串口对象
MPU6050 mpu6050;                             // 实例化一个MPU6050对象，对象名称为mpu6050

/*-------定义调试和预设变量-------*/
float Balance_ANG = 5.2;                         // 测试出的静态机械平衡角度。
float ANG_Kp = 12.00, ANG_Ki = 0.75, ANG_Kd = 0.65; // 反复调试得到角度环的Kp Ki Kd的值

/*-------定义平衡车控制变量-------*/
float Keep_Angle = 5.2, ANG_DIF_Val, ANG_INTG_Val; // 平衡车需要保持的角度，存在的角度偏差，偏差积分变量
float AngleX, AngleY, GyroX, GyroZ, AccZ;          // Mpu6050输出的角度值为浮点数，两位有效小数
int ANG_PWM;                                       // 定义角度PWM

int16_t ax, ay, az, gx, gy, gz; // 定义三轴加速度，三轴陀螺仪的变量
// float AngleX;
// float GyroX, GyroY, GyroZ;       //用于陀螺仪算出的各轴角速度

/*-------Kalman_Filter函数变量-------*/
float Q_angle = 0.001; // 陀螺仪噪声的协方差
float Q_gyro = 0.1;    // 陀螺仪漂移噪声的协方差
float R_angle = 0.5;   // 加速度计的协方差
char C_0 = 1;
float dt = 0.005; // dt的取值为滤波器采样时间
float K1 = 0.05;  // 含有卡尔曼增益的函数，用于计算最优估计值的偏差
float K_0, K_1, t_0, t_1;
float angle_err;
float q_bias; // 陀螺仪漂移

float accelz = 0;
float AngleX_KFM;
float GyroX_KFM;

float Pdot[4] = {0, 0, 0, 0};
float P[2][2] = {{1, 0}, {0, 1}};
float PCt_0, PCt_1, E;
// Kalman_Filter/

/*-------定义角度环PID调试程序输出电机电压PWM数值-------*/
/* 用陀螺仪返回的数据计算直立PID的PWM
   前倾陀螺仪X轴为正，后仰陀螺仪X轴为负
   车子前后移动保持平衡状态
*/
void AnglePID_PWMCount();
void View_PWM();
void MPU6050_begin();
void Motor_begin();
void Motor_DRV(int Pin1, int Pin2, int PinPwm, int PwmVal);
void Car_DRV(int Pwm);
void Serial2_DEBUG();
void Kalman_Filter(double angle_m, double gyro_m);
void Angle_calculate(int16_t ax, int16_t ay, int16_t az, int16_t gx, int16_t gy, int16_t gz, float dt, float Q_angle, float Q_gyro, float R_angle, float C_0, float K1);
void AnglePID_PWMCount()
{ // 计算电机转动需要的PWM数值
    if ((abs(AngleX) <= 65) && (abs(AngleY) < 5))
    {                                                                                // 如果小车前后倾斜角度小于60°,并且左右倾角小于5°则运行
        ANG_DIF_Val = AngleX_KFM - Keep_Angle;                                       // 计算小车偏转角度与静态平衡角度的差值。
        ANG_INTG_Val += ANG_DIF_Val;                                                 // 计算角度偏差的积分，INTG_Val为全局变量，一直积累
        ANG_INTG_Val = constrain(ANG_INTG_Val, -1000, 1000);                         // 限定误差积分的最大和最小值
        ANG_PWM = ANG_Kp * ANG_DIF_Val + ANG_Ki * ANG_INTG_Val + ANG_Kd * GyroX_KFM; // 通过调节PID计算角度环PWM数值
    }
    else
        ANG_PWM = 0;
}

/*-------★可视化PWM曲线★-------*/
/* 通过IDE串口绘图器，可显示PWM数据波形
   当串口波特率为9600时，数据只能显示
   2条超过2条后小车大幅度晃动，可能是
   通信速率低影响PWM数值计算，提高波
   特率，可以显示多条信息。
*/

void View_PWM()
{
    Serial.print("Angle =:");
    Serial.print(AngleX);
    Serial.print(',');
    Serial.print("KFM_Angle =:");
    Serial.print(AngleX_KFM);
    Serial.print(',');
    Serial.print("GyroX =:");
    Serial.print(GyroX);
    Serial.print(',');
    Serial.print("KFM_GyroX =:");
    Serial.println(GyroX_KFM);

    //  Serial.print("直立环:"); Serial.print(ANG_PWM); Serial.print(',');
    //  Serial.print("理想值:"); Serial.println(0);
}
void setup()
{
    Serial.begin(38400); // 打开串行通信,波特率大小影响print数量
    Serial2.begin(9600); // 蓝牙串口初始化
    Motor_begin();       // 电机马达初始化
    MPU6050_begin();     // 陀螺仪初始化
    // while (!Serial) {
    //   ;
    // }
    Serial2.println("I'm Ready！");
    Serial2.println("OK"); // 输出OK到手机APP调试窗口
}

void loop()
{
    Serial2_DEBUG();                                                                // 手机蓝牙调试控制
    mpu6050.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);                               // IIC获取MPU6050六轴数据 ax ay az gx gy gz
    Angle_calculate(ax, ay, az, gx, gy, gz, dt, Q_angle, Q_gyro, R_angle, C_0, K1); // 获取angle 角度和卡曼滤波
    AnglePID_PWMCount();                                                            // 角度环PWM计算
    Car_DRV(ANG_PWM);                                                               // 小车运动执行
    // View_PWM();
}

/*-------定义陀螺仪初始化程序-------*/
void MPU6050_begin()
{
    Wire.begin();
    mpu6050.initialize(); // 初始化MPU6050
    delay(5);
}

/*-------定义马达初始化程序-------*/
void Motor_begin()
{
    /*-------定义A马达驱动引脚-------*/
    pinMode(Left_PWMA, OUTPUT);
    pinMode(Left_AIN1, OUTPUT);
    pinMode(Left_AIN2, OUTPUT);
    /*-------定义B马达驱动引脚-------*/
    pinMode(Right_PWMB, OUTPUT);
    pinMode(Right_BIN1, OUTPUT);
    pinMode(Right_BIN2, OUTPUT);
    pinMode(Stby_Pin, OUTPUT);
}

/*-------定义小车控制程序-------*/
void Car_DRV(int Pwm)
{ // 两个电机转动方向镜像对称，小车向一个方向行驶
    int Left_PWM, Right_PWM;
    /*-------补偿两轮启动PWM-------*/
    if (Pwm > 0)
    {
        Left_PWM = Pwm + LStar_PWM;
        Right_PWM = Pwm + RStar_PWM;
    }
    if (Pwm < 0)
    {
        Left_PWM = Pwm - LStar_PWM;
        Right_PWM = Pwm - RStar_PWM;
    }
    if (Pwm == 0)
    {
        Left_PWM = 0;
        Right_PWM = 0;
    }

    /*-------控制电机转动-------*/
    Motor_DRV(Left_AIN1, Left_AIN2, Left_PWMA, Left_PWM);      // 输入左侧电机3个针脚和PWM数值
    Motor_DRV(Right_BIN1, Right_BIN2, Right_PWMB, -Right_PWM); // 输入右侧电机3个针脚和PWM数值
}

/*-------定义电机转动程序-------*/
void Motor_DRV(int Pin1, int Pin2, int PinPwm, int PwmVal)
{
    PwmVal = constrain(PwmVal, -255, 255); // 限定Pwm区间在-255~255
    digitalWrite(Stby_Pin, HIGH);
    analogWrite(PinPwm, abs(PwmVal)); // 设置输出的PWM数值
    if (PwmVal == 0)
    { // 如果PWM为0则输出针脚为低电压，马达停止转动
        digitalWrite(Pin1, LOW);
        digitalWrite(Pin2, LOW);
    }
    if (PwmVal > 0)
    { // 如果PWM大于0则电机顺时针转动
        digitalWrite(Pin1, HIGH);
        digitalWrite(Pin2, LOW);
    }
    if (PwmVal < 0)
    { // 如果PWM小于0则电机逆时针转动
        digitalWrite(Pin1, LOW);
        digitalWrite(Pin2, HIGH);
    }
}

/*-------定义蓝牙串口调试和控制程序-------*/
void Serial2_DEBUG()
{                               // 根据手机端发送来的串口数据控制数值增减
    while (Serial2.available()) // 当有数据时开始执行
    {
        char Receive_Char = Serial2.read(); // 读取蓝牙端发送的数据
        switch (Receive_Char)
        {
        /*-------机械平衡点调整-------*/
        case '1':
            Keep_Angle += 0.1;
            break; // 调节物理平衡点,w前倾，s后仰
        case '2':
            Keep_Angle -= 0.1;
            break;
        /*-------角度环调试-------*/
        case '3':
            ANG_Kp += 0.5;
            break; // 调节直立环 比例Kp项-
        case '4':
            ANG_Kp -= 0.5;
            break; // 调节直立环 比例Kp项+
        case '5':
            ANG_Ki += 0.05;
            break; // 调节直立环 积分项Ki-
        case '6':
            ANG_Ki -= 0.05;
            break; // 调节直立环 积分项Ki+
        case '7':
            ANG_Kd += 0.01;
            break; // 调节直立环 微分项Kd-
        case '8':
            ANG_Kd -= 0.01;
            break; // 调节直立环 微分项Kd+
        /*------控制小车前后运行------------------------*/
        case 'w':
            Keep_Angle = Balance_ANG - Drive_ANG;
            break;
        case 'b':
            Keep_Angle = Balance_ANG + Drive_ANG;
            break;
        case 's':
            Keep_Angle = Balance_ANG;
            break;
        }
        /*-------调试时PID极性限制-------*/
        if (ANG_Kp < 0)
            ANG_Kp = 0;
        if (ANG_Ki < 0)
            ANG_Ki = 0;
        if (ANG_Kd < 0)
            ANG_Kd = 0;

        /*-------串口打印输出显示-------*/
        Serial2.println("----------------");
        Serial2.println(Keep_Angle);
        Serial2.println(ANG_Kp);
        Serial2.println(ANG_Ki);
        Serial2.println(ANG_Kd);
        Serial2.println(AngleX_KFM);
        Serial2.println("----------------");

        //    delay(1);
    }
}
/*-------倾角计算-------*/
void Angle_calculate(int16_t ax, int16_t ay, int16_t az, int16_t gx, int16_t gy, int16_t gz, float dt, float Q_angle, float Q_gyro, float R_angle, float C_0, float K1)
{
    AngleX = atan2(ay, az) * (180 / PI); // 弧度转角度计算公式,负号为方向处理
    AngleY = atan2(ax, az) * (180 / PI); // 弧度转角度计算公式,负号为方向处理
    GyroX = gx / 131;                    // 陀螺仪计算的X轴角速度，负号为方向处理
    Kalman_Filter(AngleX, GyroX);        // 调用卡尔曼滤波函数
}

/*-------定义KalmanFilter函数-------*/
void Kalman_Filter(double angle_m, double gyro_m)
{
    AngleX_KFM += (gyro_m - q_bias) * dt; // 先验估计
    angle_err = angle_m - AngleX_KFM;

    Pdot[0] = Q_angle - P[0][1] - P[1][0]; // 先验估计误差协方差的微分
    Pdot[1] = -P[1][1];
    Pdot[2] = -P[1][1];
    Pdot[3] = Q_gyro;

    P[0][0] += Pdot[0] * dt; // 先验估计误差协方差微分的积分
    P[0][1] += Pdot[1] * dt;
    P[1][0] += Pdot[2] * dt;
    P[1][1] += Pdot[3] * dt;

    // 矩阵乘法的中间变量
    PCt_0 = C_0 * P[0][0];
    PCt_1 = C_0 * P[1][0];
    // 分母
    E = R_angle + C_0 * PCt_0;
    // 增益值
    K_0 = PCt_0 / E;
    K_1 = PCt_1 / E;

    t_0 = PCt_0; // 矩阵乘法的中间变量
    t_1 = C_0 * P[0][1];

    P[0][0] -= K_0 * t_0; // 后验估计误差协方差
    P[0][1] -= K_0 * t_1;
    P[1][0] -= K_1 * t_0;
    P[1][1] -= K_1 * t_1;

    q_bias += K_1 * angle_err;     // 后验估计
    GyroX_KFM = gyro_m - q_bias;   // 输出值的微分，得出最优角速度
    AngleX_KFM += K_0 * angle_err; // 后验估计，得出最优角度
}
