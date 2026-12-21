// Host regression with the real sensor, estimator and control code.
#include "main.h"
#include "balance.h"
#include "config.h"
#include "encoder.h"
#include "motor.h"
#include "mpu6050.h"
#include "telemetry.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

I2C_HandleTypeDef hi2c2;
static uint32_t now, samples;
static int id=0x68, probes, offline, motion, gy=375, ax=16384, az, pwm;
static float wheel, right_offset;
static int pulses, release_after, scl_low, clock_stuck;
int HAL_GPIO_ReadPin(int port, unsigned pin)
{
    assert(port==GPIOB);
    return pin==GPIO_PIN_10 ? !clock_stuck && !scl_low : pulses>=release_after;
}
void HAL_GPIO_WritePin(int port, unsigned pin, int value)
{
    assert(port==GPIOB);
    if (pin & GPIO_PIN_10) {
        if (scl_low && value) pulses++;
        scl_low=!value;
    }
}
uint32_t HAL_GetTick(void) { return now; }
void HAL_Delay(uint32_t ms) { now+=ms; }
float Encoder_GetRpmLeft(void) { return wheel; }
float Encoder_GetRpmRight(void) { return wheel + right_offset; }
static int left_pwm;
static int remote_test;
void Motor_SetBoth(int16_t l,int16_t r) {
    left_pwm=l;
    pwm=r;
    if (remote_test) {
        assert(l>=-1000 && l<=1000 && r>=-1000 && r<=1000);
        return;
    }
    if (!r) assert(!l);
    if (l!=r) assert(l*r>0 && fabsf((float)l)<=TRIAL_START_CAP_PWM &&
                     fabsf((float)r)<=TRIAL_START_CAP_PWM);
}

HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *h,int addr,int reg,int size,
                                   uint8_t *p,int len,int timeout)
{
    assert(h==&hi2c2 && addr==0xd0 && size==1 && timeout>0);
    if (reg==0x75) {
        assert(len==1);
        samples=0;
        ++probes;
        if (probes==1 || offline) return HAL_ERROR;
        *p=id;
        return HAL_OK;
    }
    assert(reg==0x3b && len==14);
    if (offline) return HAL_ERROR;
    int16_t data[]={ax,0,az,0,-650,gy+(motion && (samples&1) ? 800 : 0),14};
    for(int i=0;i<7;i++) {
        uint16_t v=(samples<MPU6050_CAL_WARMUP_SAMPLES) ? 0 : (uint16_t)data[i];
        *p++=v>>8;
        *p++=v;
    }
    ++samples;
    return HAL_OK;
}

static void ticks(unsigned n)
{
    for(unsigned i=0;i<n;i++) {
        now+=5;
        Balance_CheckTimeout();
        if(i%4==0) Telemetry_Task();
        Telemetry_SampleAttitude();
        Balance_Task();
    }
}

static void ready(void)
{
    Balance_Init();
    // Keep the original gain fixture independent of production defaults.
    Balance_SetPidGains(1,20,0,5);
    Balance_SetPidGains(2,0.05f,0.01f,0);
    Telemetry_Init();
    ticks(20);
    assert(!Telemetry_CanStart());
    ticks(2);
    assert(Telemetry_CanStart() && !pwm);
}

int main(void)
{
    clock_stuck=1;
    assert(!MPU6050_Prepare() && !probes && !pulses);
    clock_stuck=0;
    release_after=100;
    assert(!MPU6050_Prepare() && !probes && pulses==18 && !strcmp(MPU6050_Status(),"BUS"));
    pulses=0;
    release_after=9;
    assert(MPU6050_Prepare() && probes==2 && pulses==10);
    assert(samples==MPU6050_CAL_SAMPLES+MPU6050_CAL_WARMUP_SAMPLES);
    int16_t x,y,z;
    MPU6050_GetBias(&x,&y,&z);
    assert(x==-650 && y==375 && z==14);
    offline=1;
    assert(!MPU6050_Prepare() && !MPU6050_IsCalibrated() && !strcmp(MPU6050_Status(),"OFF"));
    offline=0;
    id=0x71;
    assert(!MPU6050_Prepare() && !strcmp(MPU6050_Status(),"ID"));
    id=0x70;
    motion=1;
    assert(!MPU6050_Prepare() && !strcmp(MPU6050_Status(),"MOV"));
    motion=0;
    ax=0;
    assert(!MPU6050_Prepare() && !strcmp(MPU6050_Status(),"ACC"));
    ax=16384;
    gy=1800;
    assert(!MPU6050_Prepare() && !strcmp(MPU6050_Status(),"GYR"));
    gy=375;
    assert(MPU6050_Prepare());
    const int trim_z=(int)lroundf(ax*tanf(BALANCE_TRIM_DEG*0.017453293f));
    az=trim_z;
    ready();
    float raw=Telemetry_GetFusedAngle();
    assert(!Balance_SetTrim(NAN) && !Balance_SetTrim(12.1f) && !Balance_SetTrim(-12.1f));
    const float shifted=BALANCE_TRIM_DEG+1.0f;
    assert(Balance_SetTrim(shifted) && !Telemetry_CanStart());
    assert(Balance_GetTargetAngle()==shifted && raw==Telemetry_GetFusedAngle());
    ticks(22);
    assert(Balance_StartTrial() && !Balance_SetTrim(-4));
    ticks(4);
    assert(pwm<0 && Balance_GetTargetAngle()==shifted && !Balance_SetTrim(0));
    Balance_SetEnable(0);
    assert(Balance_GetTrim()==shifted);
    Balance_SetEnable(1);
    ticks(6);
    assert(pwm<0 && fabsf(Balance_GetTargetAngle()-shifted)<0.001f);
    Balance_SetEnable(0);
    Balance_SetMotorTest(1);
    assert(!Balance_SetTrim(0));
    Balance_Reset();
    assert(Balance_SetTrim(10));
    ticks(25);
    assert(!Telemetry_CanStart());
    for(int direction=-1;direction<=1;direction++) {
        wheel=direction*20;
        ready();
        Balance_SetEnable(1);
        ticks(5);
        printf("wheel raw %.0f target %.3f deg\n",wheel,Balance_GetTargetAngle());
        assert(fabsf(Balance_GetTargetAngle()-BALANCE_TRIM_DEG+direction*1.004f)<.001f);
        ticks(16);
        assert(fabsf(Balance_GetTargetAngle()-BALANCE_TRIM_DEG+direction*1.020f)<.001f);
        assert(direction*pwm>0 || (!direction && !pwm));
        assert(left_pwm==pwm);
        offline=1;
        ticks(1);
        assert(!pwm && !g_balance_enable && Balance_GetState()==BAL_STATE_FALLEN);
        offline=0;
        ticks(25);
        assert(!pwm && !Balance_StartTrial());
        Balance_Reset();
    }
    for(int sign=-1;sign<=1;sign+=2) {
        wheel=right_offset=0;
        az=trim_z+sign*220;
        ready();
        Balance_SetPidGains(1,60,0,2.7f);
        Balance_SetPidGains(2,0,0,0);
        Balance_SetEnable(1);
        ticks(8);
        int base=Balance_GetPwm();
        assert(sign*base>=45 && sign*base<=47 && pwm==base && left_pwm==base);
        ticks(1);
        assert(sign*(pwm-base)==2 && left_pwm==pwm);
        ticks(5);
        assert(sign*(pwm-base)==12);
        right_offset=sign*4;
        ticks(1);
        assert(sign*(pwm-base)==8 && left_pwm==pwm);
        ticks(6);
        assert(pwm==base && left_pwm==base);
        ticks(24);
        assert(left_pwm==base && pwm==base);
        Balance_SetEnable(0);
        assert(!pwm && !left_pwm);
        right_offset=0;
        Balance_SetEnable(1);
        ticks(17);
        assert(sign*(pwm-base)==15 && left_pwm==pwm);
        wheel=sign*4;
        right_offset=-wheel;
        ticks(1);
        assert(sign*(pwm-base)==11 && left_pwm==pwm);
        wheel=right_offset=0;
        Balance_SetEnable(0);
        Balance_SetEnable(1);
        ticks(3);
        assert(left_pwm==base && pwm==base);
        Balance_SetEnable(0);
    }
    az=trim_z;
    wheel=0;
    for(int tilt=-1;tilt<=1;tilt+=2) {
        az=trim_z+tilt*760;
        ready();
        assert(Balance_StartTrial());
        ticks(3);
        assert(tilt*Balance_GetPwm()>=50 && tilt*Balance_GetPwm()<58);
        assert(tilt*pwm==tilt*Balance_GetPwm()+32 && left_pwm==pwm);
        Balance_SetEnable(0);
        az=trim_z+tilt*1060;
        ready();
        Balance_SetEnable(1);
        ticks(3);
        assert(pwm*tilt>=50 && pwm==left_pwm);
        Balance_SetEnable(0);
        ready();
        assert(Balance_StartTrial());
        ticks(3);
        assert(pwm*tilt==100 && left_pwm*tilt==100);
        // One valid speed frame, read four times by the control loop.
        wheel=tilt*5;
        ticks(4);
        assert(pwm*tilt==100 && left_pwm*tilt==100);
        // The right wheel twitches and stops. Only the left reaches 3 frames.
        right_offset=-wheel;
        ticks(4);
        assert(pwm*tilt==100 && left_pwm*tilt==100);
        ticks(4);
        assert(pwm*tilt==100 && left_pwm==Balance_GetPwm() && tilt*left_pwm<90);
        wheel=0;
        right_offset=0;
        ticks(4);
        assert(left_pwm==Balance_GetPwm() && tilt*pwm==100);
        ticks(1);
        assert(left_pwm==pwm && pwm==Balance_GetPwm());
        Balance_SetEnable(0);
        ready();
        assert(Balance_StartTrial());
        ticks(3);
        right_offset=tilt*5;
        ticks(12);
        assert(tilt*left_pwm==100 && pwm==Balance_GetPwm() && tilt*pwm<90);
        right_offset=0;
        offline=1;
        ticks(1);
        assert(!pwm && !left_pwm && Balance_GetState()==BAL_STATE_FALLEN);
        offline=0;
        Balance_Reset();
        ready();
        assert(Balance_StartTrial());
        ticks(3);
        wheel=-tilt*5; // deliberately opposite to requested motion
        ticks(4);
        assert(left_pwm==pwm && pwm==Balance_GetPwm());
        wheel=0;
        ticks(4);
        assert(left_pwm==pwm && pwm==Balance_GetPwm());
        Balance_SetEnable(0);
        az=trim_z+tilt*300;
        ready();
        assert(Balance_StartTrial());
        ticks(3);
        assert(pwm*tilt>0 && pwm*tilt<50 && left_pwm==pwm);
        Balance_SetEnable(0);
        az=trim_z+tilt*1200;
        ready();
        assert(Balance_StartTrial());
        ticks(3);
        assert(tilt*Balance_GetPwm()>=70 && tilt*Balance_GetPwm()<90);
        assert(tilt*pwm==100 && left_pwm==pwm);
        Balance_SetEnable(0);
    }
    az=trim_z;
    ready();
    Balance_SetPidGains(1,10,5,10);
    assert(Balance_StartTrial());
    ticks(1);
    gy+=6554;
    ticks(78);
    assert(pwm==TRIAL_PWM_LIMIT && Balance_GetTargetAngle()==BALANCE_TRIM_DEG);
    ticks(1);
    assert(!pwm && !g_balance_enable && Balance_GetState()==BAL_STATE_IDLE);
    gy=375;
    ready();
    Balance_SetEnable(1);
    ticks(5);
    now+=IMU_FRESH_MS+1;
    Balance_CheckTimeout();
    assert(!pwm && Balance_GetState()==BAL_STATE_FALLEN);
    ready();
    Balance_SetEnable(1);
    ticks(5);
    ax=0;
    az=0;
    ticks(1);
    assert(!pwm && Balance_GetState()==BAL_STATE_FALLEN && !Telemetry_IsAttitudeValid());
    az=16384;
    Balance_Reset();
    ticks(1);
    assert(Balance_GetState()==BAL_STATE_FALLEN);
    puts("IMU and control checks passed");
    return 0;
}
