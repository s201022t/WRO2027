#pragma once
#include <Arduino.h>
#include <hardware/adc.h>
#include <hardware/clocks.h>
#include <hardware/i2c.h>
#include <hardware/pwm.h>
#include <hardware/watchdog.h>
#include <pico/time.h>
#include "settings.h"
#include "wheel_counter.pio.h"

namespace board {
constexpr bool ages=cfg::estimator==ml::Estimate::Edge || cfg::estimator==ml::Estimate::Substep;
constexpr unsigned servoPins[]={2,3,6,7};
inline void drive(unsigned pin, int duty) {
    // One register write updates both H-bridge inputs on the same PWM slice.
    pwm_set_both_levels(pwm_gpio_to_slice_num(pin),duty>0?duty:0,duty<0?-duty:0);
}
inline void stop() {
    drive(10,0); drive(8,0);
    if (cfg::servoPowerVerified) {
        pwm_set_both_levels(1,0,0);
        pwm_set_both_levels(3,0,0);
    }
}
inline void outputs() {
    for (int pin=8;pin<=15;++pin) { gpio_init(pin); gpio_put(pin,0); gpio_set_dir(pin,GPIO_OUT); }
    pwm_config motor=pwm_get_default_config();
    pwm_config_set_wrap(&motor,999);
    pwm_config_set_clkdiv(&motor,float(clock_get_hz(clk_sys))/10000000.f);
    for (unsigned slice=4;slice<=5;++slice) {
        pwm_init(slice,&motor,false);
        pwm_set_both_levels(slice,0,0);
        pwm_set_enabled(slice,true);
    }
    for (unsigned pin=8;pin<=11;++pin) gpio_set_function(pin,GPIO_FUNC_PWM);
    if (cfg::servoPowerVerified) {
        pwm_config servo=pwm_get_default_config();
        pwm_config_set_wrap(&servo,19999);
        pwm_config_set_clkdiv(&servo,float(clock_get_hz(clk_sys))/1000000.f);
        for (unsigned slice=1;slice<=3;slice+=2) {
            pwm_init(slice,&servo,false);
            pwm_set_both_levels(slice,0,0);
            pwm_set_enabled(slice,true);
        }
        for (unsigned pin:servoPins) gpio_set_function(pin,GPIO_FUNC_PWM);
    }
    stop();
    pinMode(20,INPUT_PULLUP); pinMode(21,INPUT_PULLUP);
    adc_init();
    for (unsigned pin=26;pin<=29;++pin) adc_gpio_init(pin);
}
inline void write(int left, int right, const ml::Output& o) {
    drive(10,left*cfg::motorL); drive(8,right*cfg::motorR);
    if (cfg::servoPowerVerified)
        for (unsigned i=0;i<4;++i)
            pwm_set_gpio_level(servoPins[i],o.servoChannel==i+1?o.pulseUs:0);
}
inline void reflect(uint16_t* samples) {
    for (unsigned i=0;i<4;++i) { adc_select_input(3-i); samples[i]=adc_read(); }
}
// PIO1 optional transition age. X holds prior AB, Y current AB and OSR
// negative unchanged loop count. Each unchanged pass costs 11 SM clocks.
inline bool initAge() {
    static const uint16_t ops[]={
        pio_encode_mov(pio_isr,pio_null), pio_encode_in(pio_pins,2),
        pio_encode_mov(pio_y,pio_isr), pio_encode_jmp_x_ne_y(11),
        pio_encode_mov(pio_x,pio_osr), pio_encode_jmp_x_dec(6),
        pio_encode_mov(pio_osr,pio_x), pio_encode_mov(pio_isr,pio_x),
        pio_encode_push(false,false), pio_encode_mov(pio_x,pio_y), pio_encode_jmp(0),
        pio_encode_mov(pio_x,pio_y), pio_encode_mov(pio_osr,pio_null),
        pio_encode_mov(pio_isr,pio_null), pio_encode_push(false,false), pio_encode_jmp(0)
    };
    static const pio_program timer={ops,16,0};
    if (!pio_can_add_program(pio1,&timer)) return false;
    pio_add_program(pio1,&timer);
    return true;
}
inline bool encoder(unsigned sm, unsigned low) {
    if (pio_sm_is_claimed(pio0,sm) || (ages && pio_sm_is_claimed(pio1,sm))) return false;
    pio_sm_claim(pio0,sm);
    for (unsigned p=low;p<low+2;++p) { pio_gpio_init(pio0,p); gpio_pull_up(p); }
    auto c=wheel_counter_program_get_default_config(0);
    sm_config_set_in_pins(&c,low);
    sm_config_set_in_shift(&c,false,false,32);
    sm_config_set_out_shift(&c,true,false,32);
    pio_sm_init(pio0,sm,18,&c);
    pio_sm_put(pio0,sm,(gpio_get_all()>>low)&3);
    pio_sm_exec(pio0,sm,pio_encode_pull(false,true));
    pio_sm_exec(pio0,sm,pio_encode_mov(pio_y,pio_null));
    pio_sm_set_enabled(pio0,sm,true);
    if (ages) {
        pio_sm_claim(pio1,sm);
        auto a=pio_get_default_sm_config();
        sm_config_set_in_pins(&a,low);
        sm_config_set_in_shift(&a,false,false,32);
        pio_sm_init(pio1,sm,0,&a);
        pio_sm_exec(pio1,sm,pio_encode_mov(pio_osr,pio_null));
        pio_sm_exec(pio1,sm,pio_encode_mov(pio_x,pio_null));
        pio_sm_set_enabled(pio1,sm,true);
    }
    return true;
}
inline bool fresh(PIO pio, unsigned sm, uint32_t& v) {
    unsigned n=pio_sm_get_rx_fifo_level(pio,sm)+1;
    uint64_t end=time_us_64()+70;
    while (n) {
        if (time_us_64()>end) return false;
        if (!pio_sm_is_rx_fifo_empty(pio,sm)) { v=0u-pio_sm_get(pio,sm); --n; }
    }
    return true;
}
inline bool counts(uint32_t& x,uint32_t& y) {
    return fresh(pio0,0,x) && fresh(pio0,1,y);
}
inline bool sample(unsigned sm, uint32_t& value, float& age) {
    age=-1;
    if (!fresh(pio0,sm,value)) return false;
    if (ages) {
        uint32_t ticks=0, confirm=0;
        if (!fresh(pio1,sm,ticks) || !fresh(pio0,sm,confirm)) return false;
        if (confirm==value) age=float(ticks)*11/clock_get_hz(clk_sys);
    }
    return true;
}
inline bool regWrite(uint8_t a,uint8_t v) {
    uint8_t bytes[]={a,v};
    return i2c_write_timeout_us(i2c0,0x68,bytes,2,false,500)==2;
}
inline bool readReg(uint8_t a,uint8_t* b,int n) {
    return i2c_write_timeout_us(i2c0,0x68,&a,1,true,200)==1 &&
           i2c_read_timeout_us(i2c0,0x68,b,n,false,500)==n;
}
inline bool readZ(float& z) {
    uint8_t b[2];
    if (!readReg(0x47,b,2)) return false;
    int16_t raw=int16_t((b[0]<<8)|b[1]);
    if (std::abs(int(raw))>=32700) return false;
    z=raw/32.8f;
    return true;
}
inline bool initSensors(float& bias) {
    i2c_init(i2c0,400000);
    for (unsigned p=0;p<2;++p) { gpio_set_function(p,GPIO_FUNC_I2C); gpio_pull_up(p); }
    if (!pio_can_add_program(pio0,&wheel_counter_program)) return false;
    pio_add_program(pio0,&wheel_counter_program);
    if ((ages && !initAge()) || !encoder(0,18) || !encoder(1,16)) return false;
    uint8_t id;
    if (!readReg(0x75,&id,1) || id!=0x68 || !regWrite(0x6b,1)) return false;
    delay(100);
    if (!regWrite(0x1a,2) || !regWrite(0x19,0) || !regWrite(0x1b,0x10) || !regWrite(0x38,1)) return false;
    delay(100);
    uint32_t a,b,x,y;
    if (!counts(a,b)) return false;
    float lo=1000, hi=-1000, sum=0;
    for (int i=0;i<1500;++i) {
        float z;
        uint8_t status;
        if (!readReg(0x3a,&status,1) || !(status&1) || !readZ(z) || !counts(x,y) || x!=a || y!=b)
            return false;
        sum+=z; lo=std::fmin(z,lo); hi=std::fmax(z,hi);
        delay(2);
    }
    bias=sum/1500;
    return hi-lo<5 && std::fabs(bias)<10;
}
} // namespace board
