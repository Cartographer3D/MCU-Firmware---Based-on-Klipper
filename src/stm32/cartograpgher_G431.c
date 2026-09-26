#include "basecmd.h" // oid_alloc
#include "board/gpio.h" // struct gpio_adc
#include "board/misc.h" // alloc_maxsize
#include "command.h" // DECL_COMMAND
#include "sched.h" // DECL_TASK
#include "i2ccmds.h"
#include "trsync.h" // trsync_do_trigger
#include "internal.h" // GPIO
#include "board/irq.h" // irq_disable
#define num 10
DECL_CONSTANT("CARTOGRAPHER_SENSOR_FREQ_DIVISOR", 8);
DECL_CONSTANT("CARTOGRAPHER_ADC_SMOOTH_COUNT", 16);
uint32_t trigger_freq=33784425,untrigger_freq=33581718;
uint8_t idm_trigger_reason,idm_trigger_invert;
struct trsync *idm_ts;
struct i2cdev_s *idm_i2c;
//struct i2c_software *bc_is;
static uint8_t idm_status=0;//激活指标
static struct task_wake idm_update;
static struct task_wake idm_delay;
uint8_t trigger_method=0;
uint8_t idm_home_flag=0;//归零flag
uint32_t idm_hometime;
uint32_t homing_freq=0;
int32_t stack[num];
int32_t max=0;
uint8_t dur=20;
uint8_t current=0;
uint8_t start=0;
uint32_t trigger_threshold=1000;
uint8_t home_triggered=0;
uint32_t home_trigger_clock=0;
// Touch fires only once the slope drop has held this long. Motor ripple dips
// recover within half a ripple period; contact does not.
uint32_t touch_hold_ticks=0;
uint8_t drop_active=0;
uint32_t drop_clock=0;
struct gpio_adc temp_in;
struct gpio_out led;
struct gpio_out power;
struct timer idm_update_timer;
struct timer delay_timer;
//struct gpio_in complete;
uint16_t
readRegister(uint8_t reg) 
{
    uint8_t data[2]; // Buffer to store the read data

    // Read 2 bytes of data from LDC1612 channel 0
    //i2c_software_read(bc_i2c->i2c_software, 1, &reg, 2, data);
    int ret = i2c_dev_read(idm_i2c, 1, &reg, 2, data);
    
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
idm_mem_alloc(uint16_t size)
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
    i2c_dev_write(idm_i2c, 3, buffer);
    
}

void idm_sleep(uint32_t delay)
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

static uint_fast8_t
idm_task_wakeup(struct timer *timer)
{
    sched_wake_task(&idm_update);
    timer->waketime=timer->waketime+20000000;
        return SF_RESCHEDULE;
}
static uint_fast8_t
idm_delay_wakeup(struct timer *timer)
{
    sched_wake_task(&idm_delay);
    #if CONFIG_FOR_K1
      timer->waketime=timer->waketime+timer_from_us(4000);
    #else
      // Poll for a finished conversion well inside the ~1.65 ms conversion
      // period; read_ready_sample() only reads data the LDC1612 flags as new.
      timer->waketime=timer->waketime+timer_from_us(500);
    #endif
        return SF_RESCHEDULE;
}
void
idm_init(void)
{
    //uint64_t uid = 0;
    //for (int i = 0; i < 8; i++) {
    //    uid = uid<<8;
    //    uid |= ((uint32_t)global_uid[i]);
    //}
    //if(uid!=0xE6611032E365152E)
    //    return;
    power=gpio_out_setup(GPIO('B', 4), 0);
    #if CONFIG_CANSERIAL
      gpio_out_setup(GPIO('A', 3), 1);
    #endif
    //gpio_out_setup(GPIO('A', 3), 0);
    idm_sleep(50000);
    gpio_pwm_setup(GPIO('B', 6), 8, 1<<14);
    //complete=gpio_in_setup(GPIO('B', 4),0);
    led=gpio_out_setup(GPIO('A', 15), 0);
    temp_in=gpio_adc_setup(GPIO('A', 4));
    //irq_disable();
    idm_i2c= idm_mem_alloc(sizeof(*idm_i2c));
    idm_i2c->i2c_hw = i2c_setup(0, 400000,(0x2A & 0x7f));
    idm_i2c->flags |= 2;
    configuration();
    idm_update_timer.waketime=timer_read_time()+100000;
    delay_timer.waketime=timer_read_time()+100000;
    idm_update_timer.func=idm_task_wakeup;
    delay_timer.func=idm_delay_wakeup;
    sched_add_timer(&idm_update_timer);
    sched_add_timer(&delay_timer);
    //irq_enable();
}
DECL_INIT(idm_init);

void turn_off_idm(void)
{
    sched_del_timer(&idm_update_timer);
    gpio_out_write(led,1);
}

void
command_idm_stream(uint32_t *args)
{
    irq_disable();
    if(args[0])
    {
        idm_status=1;
    }
    else
    {
        idm_status=0;
    }
    irq_enable();
}
DECL_COMMAND(command_idm_stream,"cartographer_stream en=%u");
//切换激活状态
void
command_idm_set_threshold(uint32_t *args)
{
	trigger_freq=args[0];
	untrigger_freq=args[1];
}
DECL_COMMAND(command_idm_set_threshold,"cartographer_set_threshold trigger=%u untrigger=%u");

// Only read a conversion the LDC1612 flags as unread (STATUS.UNREADCONV0).
// Blind reads on a 2 ms timer against the free-running ~1.65 ms conversion
// returned duplicated and aged samples, which the touch slope below turned
// into speed-proportional noise.
#define LDC_REG_STATUS 0x18
#define LDC_STATUS_UNREADCONV0 (1 << 3)
static uint32_t
read_ready_sample(void)
{
    if (!(readRegister(LDC_REG_STATUS) & LDC_STATUS_UNREADCONV0))
        return 0;
    return read_channel();
}

static void
home_trigger(uint32_t clock)
{
    irq_disable();
    trsync_do_trigger(idm_ts, idm_trigger_reason);
    irq_enable();
    if (!home_triggered) {
        home_triggered = 1;
        home_trigger_clock = clock;
    }
}

static void
home_sample(uint32_t clock, uint32_t data)
{
    if (!trigger_method)
    {
        if(data>trigger_freq)
        {
            home_trigger(clock);
            gpio_out_write(led,1);
        }
        else if(data<untrigger_freq)
            gpio_out_write(led,0);
        return;
    }
    if(homing_freq==0)
    {
        homing_freq=data;
        return;
    }
    stack[current]=data-homing_freq;
    homing_freq=data;
    if(++current>=num)
    {
        current=0;
        start=1;
    }
    if(!start)
        return;
    int32_t avr=0;
    for(int i=0;i<num;i++)
        avr+=stack[i];
    avr=avr/num;
    // Signed: the old unsigned `threshold + avr` wrapped for a strongly
    // falling slope and could then never trigger.
    if(max-avr>(int32_t)trigger_threshold && max>100)
    {
        if(!drop_active)
        {
            drop_active=1;
            drop_clock=clock;
        }
        if(!timer_is_before(clock, drop_clock+touch_hold_ticks))
        {
            // Report where the drop began, so the hold adds press depth
            // but does not shift the measured position.
            home_trigger(drop_clock);
            // One contact per home; the plugin sends stop_home next.
            idm_home_flag=0;
        }
    }
    else
    {
        drop_active=0;
        if(avr>max)
            max=avr;
    }
}
void
command_idm_home(uint32_t *args)
{
    idm_ts=trsync_oid_lookup(args[0]);
    idm_trigger_reason=args[1];
    idm_trigger_invert=args[2];
    trigger_threshold=args[3];
    // Low byte: method. Upper bits: touch hold in ms. Older firmware only
    // tests trigger_method for non-zero, so it ignores the hold.
    trigger_method=args[4] & 0xff;
    touch_hold_ticks=timer_from_us((args[4] >> 8) * 1000);
    drop_active=0;
    homing_freq=0;
    start=0;
    max=0;
    current=0;
    home_triggered=0;
    idm_home_flag=1;
}
DECL_COMMAND(command_idm_home,"cartographer_home trsync_oid=%c trigger_reason=%c trigger_invert=%c threshold=%u trigger_method=%u");

void
command_idm_stop_home(uint32_t *args)
{
    idm_home_flag=0;
    idm_ts=NULL;
}
DECL_COMMAND(command_idm_stop_home,"cartographer_stop_home");

// Clock of the sample that fired the trigger, so the host can take the
// stepper position at the trigger instead of where the axis stopped.
void
command_idm_query_home(uint32_t *args)
{
    sendf("cartographer_home_state triggered=%c trigger_clock=%u",
          home_triggered, home_trigger_clock);
}
DECL_COMMAND(command_idm_query_home,"cartographer_query_home");

void
command_idm_base_read(uint32_t *args)
{
    uint8_t data_len=args[0];
    uint8_t offset=args[1];
    uint32_t f_count=31600800;
    uint16_t adc_count=55927;
    uint64_t data=((uint64_t)adc_count)<<32 | f_count;
    sendf("cartographer_base_data bytes=%*s offset=%hu", data_len, &data, offset);
}
DECL_COMMAND(command_idm_base_read,"cartographer_base_read len=%c offset=%hu");

void
idm_update_task(void)
{
    if(!idm_status && !idm_home_flag)
    {
        if(!sched_check_wake(&idm_update))
            return;
    }
    else if(!sched_check_wake(&idm_delay))
        return;
    uint32_t data,clock;
    clock=timer_read_time();
    data = read_ready_sample();
    if(data==0)
        return;
    if(idm_home_flag)
        home_sample(clock, data);
    if(idm_status)
    {
        uint32_t temp = 0;
        uint8_t j=0;
        while(j<16)
            if(gpio_adc_sample(temp_in)==0)
            {
                temp+=gpio_adc_read(temp_in);
                j++;
            }
        sendf("cartographer_data clock=%u data=%u temp=%u", clock, data, temp);
    }
    if(idm_home_flag && !trigger_method)
        return;
    if(data>trigger_freq)
    {
	gpio_out_write(led,1);
    }
    else if(data<untrigger_freq)
        gpio_out_write(led,0);
}
DECL_TASK(idm_update_task);
