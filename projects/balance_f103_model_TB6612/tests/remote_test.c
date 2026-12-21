// Exercise the UART ISR, main-loop parser and real balance task with simulated sensors.
#define main imu_suite
#include "imu_test.c"
#undef main
typedef struct { int Instance; } UART_HandleTypeDef;
#define USART1 1
UART_HandleTypeDef huart1 = { USART1 };
#define __get_PRIMASK() 0U
#define __disable_irq() ((void)0)
#define __set_PRIMASK(m) ((void)(m))
#define __DMB() ((void)0)
#define __HAL_UART_CLEAR_OREFLAG(u) ((void)0)
#define HAL_UART_AbortTransmit(u) HAL_OK
#define HAL_UART_Transmit_IT(u,b,n) HAL_OK
#define HAL_UART_Receive_IT(u,b,n) HAL_OK
volatile uint8_t g_flash_save_req;
#include "hc05.c"

static void byte_in(uint8_t b)
{
    rx_byte=b;
    HAL_UART_RxCpltCallback(&huart1);
}

static void send_frame(int y,int x,int sw)
{
    uint8_t frame[]={0xa5,0,y,x,0,90,sw,0x5a};
    for (unsigned i=0;i<sizeof frame;i++) byte_in(frame[i]);
    HC05_ProcessCommands();
}

int main(void)
{
    remote_test=1;
    probes=2;
    az=(int)lroundf(ax*tanf(BALANCE_TRIM_DEG*0.017453293f));
    assert(MPU6050_Prepare());
    ready();
    Balance_ResetPidGains();
    assert(HC05_StartReceive()==HAL_OK);
    send_frame(0,0,1);
    assert(!g_balance_enable);
    send_frame(0,0,0);
    send_frame(10,13,1);
    send_frame(0,0,1);
    assert(!g_balance_enable);
    send_frame(0,0,0);
    ticks(1010);
    send_frame(0,0,1);
    assert(!g_balance_enable);
    send_frame(0,0,0);
    byte_in(0xa5); byte_in('M'); byte_in(10);
    send_frame(0,0,1);
    ticks(5);
    assert(!Balance_IsMotorTest() && g_balance_enable);
    ticks(90); // event-only transmission while both sticks are centered
    send_frame(-90,90,1);
    ticks(24);
    assert(left_pwm-pwm==160 && Balance_GetTargetAngle()>BALANCE_TRIM_DEG);
    ticks(90);
    assert(left_pwm==pwm && g_balance_enable);
    send_frame(90,-90,1);
    ticks(16);
    assert(left_pwm==pwm);
    send_frame(0,0,1);
    send_frame(90,-90,1);
    ticks(24);
    assert(left_pwm-pwm==-160 && Balance_GetTargetAngle()<BALANCE_TRIM_DEG);
    send_frame(0,0,0);
    assert(!left_pwm && !pwm && !g_balance_enable);
    send_frame(0,0,2);
    send_frame(-100,0,1);
    assert(!g_balance_enable);
    byte_in('M'); byte_in(10); HC05_ProcessCommands();
    assert(!Balance_IsMotorTest());
    ticks(80);
    assert(!Balance_TakeRemote());
    byte_in('J'); byte_in(10); HC05_ProcessCommands();
    assert(!g_balance_enable);
    byte_in('B'); byte_in(10); HC05_ProcessCommands();
    ticks(4);
    assert(g_balance_enable);
    float before=Balance_GetTargetAngle();
    byte_in('J'); byte_in(10); HC05_ProcessCommands();
    assert(g_balance_enable && Balance_GetTargetAngle()==before);
    uint8_t frame[20];
    Balance_ScopeFrame(frame,HAL_GetTick());
    count=first=sending=completed=0;
    byte_in('V'); byte_in('2'); byte_in(10); HC05_ProcessCommands();
    assert(count==1 && tx_len[first]==20);
    uint8_t sum=0;
    for(int j=0;j<20;j++)sum^=(uint8_t)tx[first][j];
    assert(!sum && (tx[first][18]&15)==13);
    assert(frame[0]==0xfa && (frame[18]&15)==13);
    send_frame(-90,90,1);
    ticks(8);
    assert(left_pwm==pwm && g_balance_enable);
    send_frame(0,0,1);
    send_frame(-90,90,1);
    ticks(24);
    assert(left_pwm-pwm==160 && g_balance_enable);
    byte_in('S'); byte_in(13); HC05_ProcessCommands();
    assert(!g_balance_enable && !pwm && !left_pwm);
    puts("Remote regression passed");
    return 0;
}
