#include "basecmd.h" // oid_alloc
#include "board/gpio.h" // struct gpio_adc
#include "board/misc.h" // alloc_maxsize
#include "command.h" // DECL_COMMAND
#include "sched.h" // DECL_TASK
#include "i2ccmds.h"
#include "i2c_software.h"
#include "trsync.h" // trsync_do_trigger
#include "internal.h" // GPIO
#include "board/irq.h" // irq_disable

#define LDC_REG_STATUS        0x18
#define LDC_STATUS_UNREAD0    (1 << 3)
// CLKIN = 48 MHz / 2 = 24.0 MHz, RCOUNT = 0x088C (2188) -> t_conv = 1458.8 us
#define LDC_CONV_POLL_US      1250
#define LDC_RETRY_POLL_US     100
#define LDC_MAX_FAST_RETRIES  20
#define IDLE_REPORT_TICKS     20000000
#if CONFIG_FOR_K1
#define STREAM_MIN_US         4000
#endif

DECL_CONSTANT("CARTOGRAPHER_ADC_SMOOTH_COUNT", 16);
uint32_t trigger_freq=33784425,untrigger_freq=33581718;
uint8_t cartographer_trigger_reason,cartographer_trigger_invert;
struct trsync *cartographer_ts;
struct i2cdev_s *cartographer_i2c;
//struct i2c_software *bc_is;
uint8_t cartographer_status=0;//激活指标
static uint8_t cartographer_disabled=0;
static struct task_wake poll_wake;
static struct timer poll_timer;
static uint32_t next_report_time;
static uint8_t miss_count=0;
static uint8_t need_lock=1;
static uint8_t report_time_invalid=0;
uint8_t cartographer_home_flag=0;//归零flag
uint8_t trigger_method=0;
uint32_t homing_freq=0;
int32_t stack[6]={0,0,0,0,0,0};
int32_t max=0;
uint8_t current=0;
uint8_t start=0;
uint32_t trigger_threshold=1000;
struct gpio_adc temp_in;
struct gpio_out led;
struct gpio_out power;
//struct gpio_in complete;
uint16_t
readRegister(uint8_t reg) 
{
    uint8_t data[2]; // Buffer to store the read data

    // Read 2 bytes of data from LDC1612 channel 0
    //i2c_software_read(bc_i2c->i2c_software, 1, &reg, 2, data);
    int ret = i2c_dev_read(cartographer_i2c, 1, &reg, 2, data);
    
    i2c_shutdown_on_err(ret);

    // Convert the read data to a 16-bit value
    uint16_t value = (data[0] << 8) | data[1];

    return value;
}
uint32_t
read_channel(void)
{
    //uint8_t error = 0;
    uint16_t MSB=readRegister(0x00);
    uint16_t LSB=readRegister(0x01);
    //error = MSB >> 12;
    uint32_t data = (((uint32_t)(MSB & 0x0FFF)) << 16) | LSB;
    //readRegister(0x18);
    return data;
}

void *
cartographer_mem_alloc(uint16_t size)
{
    void *data = alloc_chunk(size);
    return data;
}//分配i2c


void writeRegister(uint8_t reg, uint16_t data) {
    uint8_t buffer[3]; // 数据缓冲区

    buffer[0] = reg; // 寄存器地址
    buffer[1] = data >> 8; // 高位字节
    buffer[2] = data; // 低位字节
    //i2c_software_write(bc_i2c->i2c_software, 3, buffer);
    i2c_dev_write(cartographer_i2c, 3, buffer);
    
}

void cartographer_sleep(uint32_t delay)
{
    uint32_t timeout = timer_read_time() + timer_from_us(delay);
    for (;;) {
        if (!timer_is_before(timer_read_time(), timeout))
            break;
    }
}

void configuration(void)
{
    uint8_t addr[7]={0x1B,0x1E,0x10,0x14,0x08,0x19,0x1A};
    uint16_t config[7]={0x020C,0xD000,0x0100,0x1001,0x088C,0x0001,0x1601};
    for(uint8_t i=0;i<7;i++)
    {
        writeRegister(addr[i],config[i]);
        //gpio_out_write(led,0);
    }
    
}
struct i2c_software {
    struct gpio_out scl_out, sda_out;
    struct gpio_in scl_in, sda_in;
    uint8_t addr;
    unsigned int ticks;
};
static uint_fast8_t
poll_timer_wakeup(struct timer *timer)
{
    sched_wake_task(&poll_wake);
    return SF_DONE;
}

static void
schedule_poll_at(uint32_t waketime)
{
    irq_disable();
    if (!cartographer_disabled && !sched_is_shutdown()) {
        sched_del_timer(&poll_timer);
        // Avoid arming the timer in the past if I2C/ADC work overran the target
        uint32_t min_target = timer_read_time() + timer_from_us(50);
        if (timer_is_before(waketime, min_target))
            waketime = min_target;
        poll_timer.waketime = waketime;
        sched_add_timer(&poll_timer);
    }
    irq_enable();
}

static void
wake_poll_now(void)
{
    if (!cartographer_disabled && !sched_is_shutdown()) {
        miss_count = 0;
        need_lock = 1;
        sched_del_timer(&poll_timer);
        sched_wake_task(&poll_wake);
    }
}

void
cartographer_shutdown(void)
{
    cartographer_home_flag = 0;
    cartographer_ts = NULL;
    cartographer_status = 0;
    miss_count = 0;
    need_lock = 1;
    report_time_invalid = 1;
    sched_check_wake(&poll_wake);
}
DECL_SHUTDOWN(cartographer_shutdown);

void
cartographer_init(void)
{
    //uint64_t uid = 0;
    //for (int i = 0; i < 8; i++) {
    //    uid = uid<<8;
    //    uid |= ((uint32_t)global_uid[i]);
    //}
    //if(uid!=0xE6611032E365152E)
    //    return;
    power=gpio_out_setup(GPIO('A', 15), 0);
    #if CONFIG_CANSERIAL
      gpio_out_setup(GPIO('A', 1), 1);
    #endif
    cartographer_sleep(50000);
    gpio_pwm_setup(GPIO('B', 4), 1, 1<<14);
    //complete=gpio_in_setup(GPIO('B', 4),0);
    led=gpio_out_setup(GPIO('B', 5), 1);
    temp_in=gpio_adc_setup(GPIO('A', 4));
    //irq_disable();
    cartographer_i2c= cartographer_mem_alloc(sizeof(*cartographer_i2c));
    cartographer_i2c->i2c_hw = i2c_setup(0, 400000,(0x2A & 0x7f));
    cartographer_i2c->flags |= 2;
    writeRegister(0x1C,0x8000);
    configuration();
    poll_timer.func = poll_timer_wakeup;
    uint32_t start_time = timer_read_time() + 100000;
    next_report_time = start_time;
    schedule_poll_at(start_time);
    //irq_enable();
}
DECL_INIT(cartographer_init);

void turn_off_cartographer(void)
{
    irq_disable();
    cartographer_disabled = 1;
    sched_del_timer(&poll_timer);
    irq_enable();
    gpio_out_write(led,1);
}

void
command_cartographer_stream(uint32_t *args)
{
    report_time_invalid = 0;
    if (args[0]) {
        cartographer_status = 1;
        next_report_time = timer_read_time();
        wake_poll_now();
    } else {
        cartographer_status = 0;
        miss_count = 0;
        next_report_time = timer_read_time() + IDLE_REPORT_TICKS;
        if (!cartographer_home_flag) {
            need_lock = 1;
            schedule_poll_at(next_report_time);
        }
    }
}
DECL_COMMAND(command_cartographer_stream,"cartographer_stream en=%u");
//切换激活状态
void
command_cartographer_set_threshold(uint32_t *args)
{
	trigger_freq=args[0];
	untrigger_freq=args[1];
}
DECL_COMMAND(command_cartographer_set_threshold,"cartographer_set_threshold trigger=%u untrigger=%u");

static void
process_home_sample(uint32_t data)
{
    if (trigger_method) {
        if (homing_freq == 0) {
            homing_freq = data;
            return;
        }
        if (current < 6) {
            stack[current] = data - homing_freq;
            homing_freq = data;
            current++;
            if (start == 0)
                return;
        } else {
            start = 1;
            current = 0;
            stack[current] = data - homing_freq;
            homing_freq = data;
            current++;
        }
        int32_t avr = 0;
        for (int i = 0; i < 6; i++)
            avr += stack[i];
        avr = avr / 6;
        if (max > trigger_threshold + avr && max > 100) {
            trsync_do_trigger(cartographer_ts, cartographer_trigger_reason);
            homing_freq = 0;
            for (int i = 0; i < 6; i++)
                stack[i] = 0;
            start = 0;
            max = 0;
            current = 0;
        } else if (avr > max) {
            max = avr;
        }
    } else {
        irq_disable();
        if (data > trigger_freq) {
            trsync_do_trigger(cartographer_ts, cartographer_trigger_reason);
            gpio_out_write(led, 1);
        } else if (data < untrigger_freq) {
            gpio_out_write(led, 0);
        }
        irq_enable();
    }
}

void
command_cartographer_home(uint32_t *args)
{
    cartographer_ts=trsync_oid_lookup(args[0]);
    cartographer_trigger_reason=args[1];
    cartographer_trigger_invert=args[2];
    trigger_threshold=args[3];
    trigger_method=args[4];
    homing_freq=0;
    start=0;
    max=0;
    current=0;
    cartographer_home_flag=1;
    wake_poll_now();
}
DECL_COMMAND(command_cartographer_home,"cartographer_home trsync_oid=%c trigger_reason=%c trigger_invert=%c threshold=%u trigger_method=%u");

void
command_cartographer_stop_home(uint32_t *args)
{
    cartographer_home_flag=0;
    cartographer_ts=NULL;
}
DECL_COMMAND(command_cartographer_stop_home,"cartographer_stop_home");

void
command_cartographer_base_read(uint32_t *args)
{
    uint8_t data_len=args[0];
    uint8_t offset=args[1];
    uint32_t f_count=32917500;
    uint16_t adc_count=55927;
    uint64_t data=((uint64_t)adc_count)<<32 | f_count;
    sendf("cartographer_base_data bytes=%*s offset=%hu", data_len, &data, offset);
}
DECL_COMMAND(command_cartographer_base_read,"cartographer_base_read len=%c offset=%hu");

void
cartographer_poll_task(void)
{
    if (!sched_check_wake(&poll_wake))
        return;
    if (cartographer_disabled || sched_is_shutdown())
        return;

    uint32_t clock = timer_read_time();
    if (report_time_invalid) {
        // Rebase after shutdown so next_report_time cannot wrap past 2^31 ticks
        next_report_time = clock;
        report_time_invalid = 0;
    }
    uint16_t status = readRegister(LDC_REG_STATUS);
    if (!(status & LDC_STATUS_UNREAD0)) {
        uint32_t now = timer_read_time();
        if (miss_count < LDC_MAX_FAST_RETRIES) {
            miss_count++;
            need_lock = 0;
            schedule_poll_at(now + timer_from_us(LDC_RETRY_POLL_US));
        } else if (cartographer_status || cartographer_home_flag) {
            need_lock = 1;
            if (!timer_is_before(now, next_report_time))
                next_report_time = now;
            schedule_poll_at(now + timer_from_us(LDC_CONV_POLL_US));
        } else {
            miss_count = 0;
            need_lock = 1;
            next_report_time = now + IDLE_REPORT_TICKS;
            schedule_poll_at(next_report_time);
        }
        return;
    }

    miss_count = 0;

    uint32_t data = read_channel();
    if (data != 0) {
        if (cartographer_home_flag)
            process_home_sample(data);

        uint8_t should_report = 0;
        if (cartographer_status) {
#if CONFIG_FOR_K1
            if (!timer_is_before(clock, next_report_time))
                should_report = 1;
#else
            should_report = 1;
#endif
        } else if (!timer_is_before(clock, next_report_time)) {
            should_report = 1;
        }

        if (should_report) {
#if CONFIG_FOR_K1
            if (cartographer_status) {
                next_report_time += timer_from_us(STREAM_MIN_US);
                if (!timer_is_before(clock, next_report_time))
                    next_report_time = clock + timer_from_us(STREAM_MIN_US);
            } else {
                next_report_time = clock + IDLE_REPORT_TICKS;
            }
#else
            next_report_time = clock + IDLE_REPORT_TICKS;
#endif
            uint32_t temp = 0;
            uint8_t j = 0;
            while (j < 16) {
                if (gpio_adc_sample(temp_in) == 0) {
                    temp += gpio_adc_read(temp_in);
                    j++;
                }
            }
            sendf("cartographer_data clock=%u data=%u temp=%u", clock, data, temp);
            if (data > trigger_freq)
                gpio_out_write(led, 1);
            else if (data < untrigger_freq)
                gpio_out_write(led, 0);
        }
    } else if (!timer_is_before(clock, next_report_time)) {
        next_report_time = clock;
    }

    if (cartographer_status || cartographer_home_flag) {
        // Half-step until the first UNREAD0 miss to phase-lock onto the conversion edge
        uint32_t poll_us = need_lock ? (LDC_CONV_POLL_US / 2) : LDC_CONV_POLL_US;
        schedule_poll_at(clock + timer_from_us(poll_us));
    } else {
        need_lock = 1;
        uint32_t target = next_report_time;
        uint32_t now = timer_read_time();
        if (timer_is_before(target, now + timer_from_us(50)))
            target = now + IDLE_REPORT_TICKS;
        schedule_poll_at(target);
    }
}
DECL_TASK(cartographer_poll_task);
