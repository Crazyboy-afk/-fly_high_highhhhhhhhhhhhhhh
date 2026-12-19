/* PIC18F4520 | DRONE | 8 MHz | 9600 8N1 | PCA9685 CH0/1/14/15 */
#include <xc.h>
#include <pic18f4520.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#pragma config OSC = INTIO67
#pragma config WDT = OFF
#pragma config PWRT = ON
#pragma config BOREN = ON
#pragma config PBADEN = OFF
#pragma config LVP = OFF
#pragma config MCLRE = ON
#pragma config FCMEN = OFF
#pragma config IESO = OFF
#pragma config XINST = OFF
#define _XTAL_FREQ 8000000UL
#define MOTOR_COUNT 4U
// Physical PCA9685 channel for each logical motor M1..M4.
static const uint8_t motor_channel[MOTOR_COUNT] = {0U, 1U, 14U, 15U};
#define PCA_ADDR 0x40U
#define PRESCALE 3U
#define WAIT_LIMIT 2000U

/* Bench-only roll assistance. Physical layout confirmed by user.
 * Verify correction sign with propellers removed, then on a restrained rig.
 * Enable USE_PCA_OE only after wiring and testing the hardware inhibit.
 * OE requires external 10k pull-up to PCA VDD (3.3V); RA4 open-drain
 * sinks OE. Do not wire 5V push-pull to OE. Ensure no OE pull-down defeats it.
 */
#define ROLL_LAYOUT_CONFIRMED 1
#define USE_PCA_OE 0
/* Software-only roll test: REMOVE PROPELLERS. Not flight-qualified.
 * This cap limits roll-test PWM, not motor current or mechanical risk.
 * Manual mode retains its original range. OE is still required for
 * an independent hardware inhibit if the I2C bus fails. */
#define ALLOW_SOFTWARE_ROLL_BENCH 1
#define ROLL_BENCH_MAX_DUTY 100U
#define ROLL_WARN_ANGLE 25.0f
#define ROLL_WARN_RATE 150.0f
#define ROLL_CLEAR_ANGLE 20.0f
#define ROLL_CLEAR_RATE 100.0f
#define ROLL_SIGN 1.0f
/* Array order: CH0 left front, CH1 right front,
 * CH14 right rear, CH15 left rear. Left = base - delta, right = base + delta. */
static const int8_t roll_side[MOTOR_COUNT]={-1,1,1,-1};
#define MPU_ADDR 0x68U
#define LINK_TIMEOUT_MS 4000U
#define ATT_OFF 0U
#define ATT_WARM 1U
#define ATT_CAL 2U
#define ATT_RUN 3U
static uint8_t duty[MOTOR_COUNT]={0};      /* last successfully written PWM */
static uint8_t base[MOTOR_COUNT]={0};      /* operator's requested PWM */
static bool ready=false, stop_warning=false;
static bool adc_mode=false, adc_armed=false, roll_control=false;
static bool roll_warning=false;
static uint8_t att_state=ATT_OFF, cal_count=0;
static uint16_t att_last=0, last_keep=0, last_retry=0;
static int32_t cal_sum=0;
static float gyro_bias_raw=0.0f, roll_deg=0.0f, gyro_dps=0.0f, correction_pwm=0.0f;
static bool att_report=false;
static uint8_t line_len=0;
static bool line_bad=false;
static uint8_t line[12];
static volatile uint16_t ms_tick=0;
#define RX_MASK 63U
static volatile uint8_t rx_head=0, rx_tail=0;
static volatile bool rx_error=false, rx_stop=false;
static volatile uint8_t rx_buf[64];
static uint8_t tx_head=0, tx_tail=0;
static char tx_buf[256];
#if USE_PCA_OE
#define oe_disable() do { TRISAbits.TRISA4=1; } while(0)
#else
#define oe_disable() do {} while(0)
#endif
static void oe_enable(void) {
#if USE_PCA_OE
    uint8_t g=INTCONbits.GIE;
    INTCONbits.GIE=0;
    if(!rx_stop && !rx_error) { LATAbits.LATA4=0; TRISAbits.TRISA4=0; }
    INTCONbits.GIE=g;
#endif
}
static uint16_t now_ms(void) {
    uint16_t n; uint8_t g=INTCONbits.GIE;
    INTCONbits.GIE=0; n=ms_tick; INTCONbits.GIE=g; return n;
}
static bool due(uint16_t now,uint16_t since,uint16_t interval) {
    return (uint16_t)(now-since)>=interval;
}
static void timer0_reload(void) {
    TMR0H=0xFF; TMR0L=0x06; INTCONbits.TMR0IF=0;
}
static void clock_start(void) {
    RCONbits.IPEN=0; T0CON=0x02; timer0_reload();
    INTCONbits.TMR0IE=1; T0CONbits.TMR0ON=1;
    PIE1bits.RCIE=1; INTCONbits.PEIE=1; INTCONbits.GIE=1;
}
void __interrupt() ISR(void) {
    if(INTCONbits.TMR0IE && INTCONbits.TMR0IF) { timer0_reload(); ++ms_tick; }
    if(PIE1bits.RCIE && RCSTAbits.OERR) {
        RCSTAbits.CREN=0; RCSTAbits.CREN=1; rx_error=true; oe_disable();
    }
    while(PIE1bits.RCIE && PIR1bits.RCIF) {
        bool bad=RCSTAbits.FERR; uint8_t v=RCREG, n=(rx_head+1U)&RX_MASK;
        if(bad || n==rx_tail) { rx_error=true; oe_disable(); }
        if(v=='!' && !bad) { rx_stop=true; oe_disable(); }
        else if(!rx_error && !rx_stop) { rx_buf[rx_head]=v; rx_head=n; }
    }
}
static void system_init(void) {
    oe_disable();
    OSCTUNEbits.PLLEN=0; OSCCONbits.IRCF=7; OSCCONbits.SCS=2;
    while (!OSCCONbits.IOFS) {}
    ADCON1=0x0F; CMCON=7; TRISEbits.PSPMODE=0;
    LATDbits.LATD3=0; TRISDbits.TRISD3=0;
    CCP1CON=0; CCP2CON=0; INTCONbits.GIE=0; INTCONbits.PEIE=0;
}
static void uart_init(void) {
    TRISCbits.TRISC6=1; TRISCbits.TRISC7=1;
    RCSTA=0; TXSTA=0; BAUDCON=0;
    TXSTAbits.BRGH=1; BAUDCONbits.BRG16=1; SPBRGH=0; SPBRG=207;
    RCSTAbits.SPEN=1; TXSTAbits.TXEN=1; RCSTAbits.CREN=1;
}
/* Nonblocking UART: diagnostic output can be dropped if queue is full. */
static void putch_uart(char c) {
    uint8_t next=(uint8_t)(tx_head+1U);
    if(next!=tx_tail) { tx_buf[tx_head]=c; tx_head=next; }
}
static void tx_service(void) {
    if(tx_tail!=tx_head && PIR1bits.TXIF) { TXREG=tx_buf[tx_tail]; ++tx_tail; }
}
static uint8_t tx_free(void) { return (uint8_t)(tx_tail-tx_head-1U); }
static void print_uint(uint16_t x) {
    char b[5]; uint8_t i=0;
    do { b[i++]=(char)('0'+x%10U); x/=10U; } while(x);
    while(i) putch_uart(b[--i]);
}
static void print_tenth(float x) {
    uint16_t v;
    if(x<0.0f) { putch_uart('-'); x=-x; }
    if(x>6553.0f) x=6553.0f;
    v=(uint16_t)(x*10.0f+0.5f);
    print_uint(v/10U); putch_uart('.'); putch_uart((char)('0'+v%10U));
}
static void text(const char *s) { while (*s) putch_uart(*s++); }
static void status(void) {
    if(tx_free()<55U) return;
    for (uint8_t i=0;i<MOTOR_COUNT;i++) {
        uint8_t n=duty[i];
        putch_uart('M'); putch_uart('1'+i); putch_uart(':');
        if(n==100) text("100");
        else { if(n>=10) putch_uart('0'+n/10); putch_uart('0'+n%10); }
        putch_uart('%'); if(i+1<MOTOR_COUNT) text("  ");
    }
    text("\r\n");
}
static void i2c_init(void) {
    SSPCON1=0; SSPCON2=0; TRISCbits.TRISC3=1; TRISCbits.TRISC4=1;
    SSPSTAT=0x80; SSPADD=19; PIR1bits.SSPIF=0; PIR2bits.BCLIF=0;
    SSPCON1=0x28;
}
static bool idle(void) {
    for(uint16_t i=0;i<WAIT_LIMIT;i++) {
        if(PIR2bits.BCLIF) return false;
        if(!(SSPCON2&0x1F) && !(SSPSTAT&4)) return true;
        __delay_us(1);
    } return false;
}
static bool event(void) {
    for(uint16_t i=0;i<WAIT_LIMIT;i++) {
        if(PIR2bits.BCLIF) return false;
        if(PIR1bits.SSPIF) return true;
        __delay_us(1);
    } return false;
}
static bool op(uint8_t bits) {
    if(!idle()) return false;
    PIR1bits.SSPIF=0; SSPCON2=bits; return event();
}
static bool send(uint8_t v) {
    if(!idle()) return false;
    PIR1bits.SSPIF=0; SSPCON1bits.WCOL=0; SSPBUF=v;
    return !SSPCON1bits.WCOL && event() && !SSPCON2bits.ACKSTAT;
}
static bool write_device(uint8_t addr,uint8_t reg,const uint8_t *p,uint8_t n) {
    if(!op(1)) return false;
    bool ok=send(addr<<1)&&send(reg);
    for(uint8_t i=0;i<n&&ok;i++) ok=send(p[i]);
    bool stop=op(4); return ok&&stop;
}
static bool write_regs(uint8_t reg,const uint8_t *p,uint8_t n) {
    return write_device(PCA_ADDR,reg,p,n);
}
static bool wr(uint8_t reg,uint8_t v) { return write_regs(reg,&v,1); }
static bool read_device(uint8_t addr,uint8_t reg,uint8_t *p,uint8_t n) {
    if(!n || !op(1)) return false;
    bool ok=send(addr<<1)&&send(reg)&&op(2)&&send((addr<<1)|1U);
    for(uint8_t i=0;i<n && ok;i++) {
        ok=op(8);
        if(ok) { p[i]=SSPBUF; ok=op(i+1U==n?0x30:0x10); }
    }
    bool stop=op(4); return ok&&stop;
}
static bool rd(uint8_t reg,uint8_t *v) { return read_device(PCA_ADDR,reg,v,1); }
static void encode(uint8_t n,uint8_t *p) {
    p[0]=p[1]=p[2]=p[3]=0;
    if(!n) p[3]=0x10;
    else if(n==100) p[1]=0x10;
    else { uint16_t x=(uint16_t)((4096UL*n+50UL)/100UL); p[2]=(uint8_t)x; p[3]=(uint8_t)(x>>8); }
}
static bool active(void) {
    for(uint8_t i=0;i<MOTOR_COUNT;i++) if(duty[i] || base[i]) return true;
    return false;
}
static bool apply(const uint8_t *next) {
    uint8_t buf[4]; bool running=false;
    for(uint8_t i=0;i<MOTOR_COUNT;i++) if(next[i]) running=true;
    if(!running) oe_disable();
    for(uint8_t i=0;i<MOTOR_COUNT;i++) {
        if(rx_stop || rx_error) { oe_disable(); return false; }
        encode(next[i],buf);
        if(!write_regs(0x06U+4U*motor_channel[i],buf,sizeof buf)) { oe_disable(); return false; }
    }
    for(uint8_t i=0;i<MOTOR_COUNT;i++) duty[i]=next[i];
    if(running) oe_enable();
    LATDbits.LATD3=running; return true;
}
static bool stop_all(void) {
    const uint8_t zero[MOTOR_COUNT]={0};
    oe_disable(); roll_control=false; roll_warning=false;
    for(uint8_t i=0;i<MOTOR_COUNT;i++) base[i]=0;
    return apply(zero);
}
static bool pca_init(void) {
    oe_disable();
    /* Also force the formerly used CH4 OFF, but never drive it again. */
    if(!wr(0x19U,0x10)) return false;
    for(uint8_t i=0;i<MOTOR_COUNT;i++) if(!wr(0x09U+4U*motor_channel[i],0x10)) return false;
    if(!wr(0x00,0x30)||!wr(0x01,0x04)||!wr(0xFE,PRESCALE)) return false;
    if(!stop_all()||!wr(0x00,0x20)) return false;
    __delay_ms(5); return wr(0x00,0xA0)&&stop_all();
}
static void keep(void) { last_keep=now_ms(); }
static void parser_reset(void) { line_len=0; line_bad=false; }
static void fault(void) {
    oe_disable(); ready=false; roll_control=false; roll_warning=false; adc_mode=false; adc_armed=false;
    att_state=ATT_OFF; att_report=false; parser_reset();
    for(uint8_t i=0;i<MOTOR_COUNT;i++) base[i]=0;
    last_retry=now_ms(); LATDbits.LATD3=0; i2c_init();
    bool ok=true;
    for(uint8_t i=0;i<MOTOR_COUNT;i++) if(!wr(0x09U+4U*motor_channel[i],0x10)) ok=false;
    if(!wr(0x19U,0x10)) ok=false;
    if(ok) { for(uint8_t i=0;i<MOTOR_COUNT;i++) duty[i]=0; }
    else if(!stop_warning) { text("STOP FAILED: CUT POWER\r\n"); stop_warning=true; }
}
static void service_tick(void) {
    if(ready && due(now_ms(),last_keep,LINK_TIMEOUT_MS) && (active() || adc_mode || roll_control)) {
        adc_mode=false; adc_armed=false; parser_reset();
        if(stop_all()) text("LINK TIMEOUT: STOP\r\n"); else fault();
    }
}
static uint8_t clamp(int n) { return n<0?0:n>100?100:(uint8_t)n; }
/* Fixed-rig roll test: retain the requested differential at high throttle
 * by reducing common PWM when the upper output would saturate. Zero throttle
 * stays zero. No independent hardware inhibit when USE_PCA_OE is zero. */
static bool apply_base(void) {
    uint8_t next[MOTOR_COUNT];
    int delta=0;
    int center=0;
    if(roll_control) {
        if(att_state!=ATT_RUN || due(now_ms(),att_last,100U)) return false;
        float pct=ROLL_SIGN*correction_pwm*100.0f/4096.0f;
        delta=(int)(pct+(pct>=0.0f?0.5f:-0.5f));
        int ceiling=100;
#if !USE_PCA_OE
        ceiling=ROLL_BENCH_MAX_DUTY;
#endif
        for(uint8_t i=0;i<MOTOR_COUNT;i++) {
            if(base[i]!=base[0]) return false;
        }
        center=base[0];
        if(center>ceiling) center=ceiling;
        int magnitude=delta<0?-delta:delta;
        if(magnitude>center) magnitude=center;
        if(magnitude>ceiling/2) magnitude=ceiling/2;
        delta=delta<0?-magnitude:magnitude;
        if(center+magnitude>ceiling) center=ceiling-magnitude;
    }
    bool changed=false;
    for(uint8_t i=0;i<MOTOR_COUNT;i++) {
        next[i]=clamp((roll_control?center:(int)base[i])+roll_side[i]*delta);
        if(next[i]!=duty[i]) changed=true;
    }
    return !changed || apply(next);
}
static bool mpu_write(uint8_t reg,uint8_t v) { return write_device(MPU_ADDR,reg,&v,1); }
static int16_t read_i16(uint8_t h,uint8_t l) { return (int16_t)(((uint16_t)h<<8)|l); }
static bool mpu_sample(int16_t *ay,int16_t *az,int16_t *gx) {
    uint8_t raw[14];
    if(!read_device(MPU_ADDR,0x3B,raw,14)) return false;
    *ay=read_i16(raw[2],raw[3]); *az=read_i16(raw[4],raw[5]);
    *gx=read_i16(raw[8],raw[9]); return true;
}
static void attitude_fail(void) {
    att_state=ATT_OFF; i2c_init(); text("MPU ERROR: ATTITUDE OFF\r\n");
    /* If a shared-bus fault occurs during motor operation, attempt safe stop. */
    if(ready && (active() || roll_control)) { adc_mode=false; adc_armed=false; if(!stop_all()) fault(); }
    if(att_report) { att_report=false; text("ATT: UNAVAILABLE\r\n"); }
}
static void attitude_set(bool on) {
    uint8_t id=0;
    if(!on) { att_state=ATT_OFF; att_report=false; text("ATTITUDE OFF\r\n"); return; }
    if(active() || !ready) { att_report=false; text("STOP MOTORS / WAIT PCA FIRST\r\n"); return; }
    if(!read_device(MPU_ADDR,0x75,&id,1) || id!=0x68U || !mpu_write(0x6B,0x01)) {
        attitude_fail(); return;
    }
    att_last=now_ms(); att_state=ATT_WARM;
    cal_count=0; cal_sum=0; text("ATTITUDE CALIBRATING: KEEP LEVEL STILL\r\n");
}
static void attitude_service(void) {
    uint16_t now=now_ms(), dt=(uint16_t)(now-att_last);
    int16_t ay,az,gx; float accel,c;
    if(att_state==ATT_OFF) return;
    if(att_state==ATT_WARM) {
        if(dt<100U) return;
        if(!mpu_write(0x1A,0x03) || !mpu_write(0x1B,0x00) || !mpu_write(0x1C,0x00)) {
            attitude_fail(); return;
        }
        att_state=ATT_CAL; att_last=now_ms(); return;
    }
    if(dt<(att_state==ATT_CAL?10U:20U)) return;
    att_last=now;
    if(!mpu_sample(&ay,&az,&gx)) { attitude_fail(); return; }
    if(att_state==ATT_CAL) {
        cal_sum+=gx;
        if(++cal_count>=100U) {
            gyro_bias_raw=(float)cal_sum/100.0f;
            roll_deg=atan2f((float)ay,(float)az)*57.2957795f;
            gyro_dps=0.0f; correction_pwm=0.0f;
            att_state=ATT_RUN; text("ATTITUDE ON\r\n");
        }
        return;
    }
    gyro_dps=((float)gx-gyro_bias_raw)/131.0f;
    accel=atan2f((float)ay,(float)az)*57.2957795f;
    /* Actual elapsed time accounts for I2C and UART scheduling jitter. */
    if(dt>100U) roll_deg=accel;
    else {
        float seconds=(float)dt*0.001f;
        float alpha=0.48f/(0.48f+seconds);
        roll_deg=alpha*(roll_deg+gyro_dps*seconds)+(1.0f-alpha)*accel;
    }
    c=-10.0f*roll_deg-2.0f*gyro_dps;
    if(c>350.0f) c=350.0f;
    if(c< -350.0f) c=-350.0f;
    correction_pwm=c;
    if(roll_control) {
        /* A large attitude error is not itself a communication fault.
         * Keep bounded PD correction while fresh measurements are available.
         * Stale timing or real I2C/UART faults retain the original stop path. */
        if(dt>75U) {
            adc_mode=false; adc_armed=false;
            if(!stop_all()) fault();
            text("ROLL DATA STALE: STOP\r\n");
            return;
        }
        if(!roll_warning && (fabsf(roll_deg)>ROLL_WARN_ANGLE ||
                             fabsf(gyro_dps)>ROLL_WARN_RATE)) {
            roll_warning=true;
            text("ROLL WARNING: BOUNDED CORRECTION\r\n");
        } else if(roll_warning && fabsf(roll_deg)<ROLL_CLEAR_ANGLE &&
                  fabsf(gyro_dps)<ROLL_CLEAR_RATE) {
            roll_warning=false;
            text("ROLL RECOVERED\r\n");
        }
        if(!apply_base()) fault();
    }
}
static void attitude_query(void) {
    att_report=true;
    if(att_state==ATT_OFF) attitude_set(true);
    else if(att_state!=ATT_RUN) text("ATT: CALIBRATING\r\n");
}
static void attitude_report_service(void) {
    if(!att_report || att_state!=ATT_RUN || tx_free()<90U) return;
    att_report=false;
    text("ROLL:"); print_tenth(roll_deg); text(" deg GYRO:"); print_tenth(gyro_dps);
    text(" dps PD:"); print_tenth(correction_pwm); text(" AUTO:");
    text(roll_control?"ON\r\n":"OFF\r\n");
}
static bool toggle_roll(void) {
    if(roll_control) {
        adc_mode=false; adc_armed=false;
        if(!stop_all()) return false;
        text("ROLL CONTROL OFF: STOP\r\n"); return true;
    }
#if !ROLL_LAYOUT_CONFIRMED
    text("ROLL LOCKED: VERIFY LAYOUT\r\n"); return true;
#elif !USE_PCA_OE && !ALLOW_SOFTWARE_ROLL_BENCH
    text("ROLL LOCKED: OE NOT ENABLED\r\n"); return true;
#else
    if(!ready || active()) { text("STOP MOTORS FIRST\r\n"); return true; }
    if(att_state!=ATT_RUN) { attitude_query(); text("PRESS M AFTER CALIBRATION\r\n"); return true; }
    if(due(now_ms(),att_last,75U) || fabsf(roll_deg)>=5.0f || fabsf(gyro_dps)>=10.0f) {
        text("KEEP LEVEL AND STILL\r\n"); return true;
    }
    roll_warning=false; roll_control=true; keep();
#if !USE_PCA_OE
    text("ROLL BENCH ON: ZERO THROTTLE; NO OE\r\n");
#else
    text("ROLL CONTROL ON: ZERO THROTTLE\r\n");
#endif
    return true;
#endif
}
static bool command(uint8_t c) {
    const char up[]="QWER", down[]="ASDF", off[]="ZXCV";
    uint8_t next[MOTOR_COUNT]; bool valid=false, individual=false;
    if(c>='a'&&c<='z') c-='a'-'A';
    if(c=='I') { attitude_query(); return true; }
    if(c=='M') return toggle_roll();
    if(c=='K') { if(ready && !adc_mode) keep(); return true; }
    if(c=='0' || c=='!') {
        adc_mode=false; adc_armed=false; parser_reset();
        if(!ready) { fault(); return true; }
        if(!stop_all()) return false;
        keep(); text("STOP\r\n"); status(); return true;
    }
    if(c=='.' || c=='/') {
        adc_mode=false; adc_armed=false;
        if(!ready) { text("PWM NOT READY\r\n"); return true; }
        if(!stop_all()) return false;
        keep();
        if(c=='.') { adc_mode=true; text("ADC MODE: SET KNOB TO ZERO\r\n"); }
        else text("MANUAL MODE\r\n");
        status(); return true;
    }
    if(c=='P') { if(ready) status(); else text("PWM NOT READY\r\n"); return true; }
    if(c=='T') {
        uint8_t v; text("BLUETOOTH OK\r\n");
        if(!ready) { text("PCA9685 NOT READY\r\n"); return true; }
        if(!rd(0xFE,&v)||v!=PRESCALE) return false;
        text("PCA9685 OK\r\n"); status(); return true;
    }
    for(uint8_t i=0;i<MOTOR_COUNT;i++) {
        next[i]=base[i];
        if(c==up[i]) { next[i]=clamp((int)base[i]+5); valid=individual=true; }
        else if(c==down[i]) { next[i]=clamp((int)base[i]-5); valid=individual=true; }
        else if(c==off[i]) { next[i]=0; valid=individual=true; }
        else if(c>='1'&&c<='9') { next[i]=(c-'0')*10; valid=true; }
        else if(c=='H') { next[i]=100; valid=true; }
        else if(c=='U'||c=='J'||c=='+'||c=='-') {
            next[i]=clamp((int)base[i]+(c=='U'?5:c=='J'?-5:c=='+'?1:-1)); valid=true;
        }
    }
    if(!valid) return true;
    if(!ready) { text("PWM NOT READY\r\n"); return true; }
    if(roll_control && individual) {
        /* Individual motor commands leave roll mode and stop all first. */
        adc_mode=false; adc_armed=false;
        if(!stop_all()) return false;
        text("ROLL OFF: STOP; REISSUE MANUAL COMMAND\r\n"); return true;
    }
    if(att_state==ATT_WARM || att_state==ATT_CAL) {
        text("WAIT ATTITUDE CALIBRATION\r\n"); return true;
    }
    adc_mode=false; adc_armed=false;
    for(uint8_t i=0;i<MOTOR_COUNT;i++) base[i]=next[i];
    if(!apply_base()) return false;
    keep(); status(); return true;
}
static uint8_t crc8(const uint8_t *p, uint8_t n) {
    uint8_t crc=0;
    while(n--) {
        crc ^= *p++;
        for(uint8_t i=0;i<8;i++)
            crc=(uint8_t)((crc<<1)^((crc&0x80U)?0x07U:0U));
    }
    return crc;
}
static int hex_value(uint8_t c) {
    if(c>='0' && c<='9') return c-'0';
    if(c>='A' && c<='F') return c-'A'+10;
    if(c>='a' && c<='f') return c-'a'+10;
    return -1;
}
static bool adc_line(const uint8_t *s,uint8_t n) {
    if(n!=11 || s[0]!='A' || s[1]!='D' || s[2]!='C' || s[3]!=':' || s[8]!='*') return true;
    uint16_t raw=0;
    for(uint8_t i=4;i<8;i++) {
        if(s[i]<'0' || s[i]>'9') return true;
        raw=(uint16_t)(raw*10U+s[i]-'0');
    }
    int hi=hex_value(s[9]),lo=hex_value(s[10]);
    if(hi<0 || lo<0 || raw>1023U || crc8(s,8)!=(uint8_t)((hi<<4)|lo)) return true;
    if(!ready || !adc_mode) return true;
    uint8_t pct=(uint8_t)((100UL*raw+511UL)/1023UL);
    if(raw<=10U) pct=0;
    if(!adc_armed) {
        if(raw>10U) { keep(); return true; }
        adc_armed=true; text("ADC ARMED\r\n");
    }
    if(att_state==ATT_WARM || att_state==ATT_CAL) { adc_armed=false; keep(); return true; }
    for(uint8_t i=0;i<MOTOR_COUNT;i++) base[i]=pct;
    if(!apply_base()) return false;
    keep();
    if(tx_free()>=75U) { text("ADC:"); print_uint(raw); text(" THROTTLE:"); print_uint(base[0]); text("%\r\n"); status(); }
    return true;
}
/* Exactly one ASCII command or one validated ADC line, terminated by CR/LF.
 * Never interpret letters/digits embedded in a malformed ADC line as commands. */
static bool receive_byte(uint8_t v) {
    if(v=='\r' || v=='\n') {
        bool ok=true;
        if(!line_bad && line_len) {
            if(line_len==1U) ok=command(line[0]);
            else ok=adc_line(line,line_len);
        }
        parser_reset(); return ok;
    }
    if(v<32U || v>126U || line_len>=sizeof line) { line_bad=true; return true; }
    if(!line_bad) line[line_len++]=v;
    return true;
}
void main(void) {
    system_init(); uart_init(); i2c_init();
    /* No startup delay with outputs enabled. */
    clock_start(); keep(); last_retry=(uint16_t)(now_ms()-1000U);
    text("DRONE READY\r\n");
    for(;;) {
        bool error,stop,have=false; uint8_t c=0;
        INTCONbits.GIE=0;
        error=rx_error; stop=rx_stop; rx_error=false; rx_stop=false;
        if(error || stop) rx_tail=rx_head;
        else if(rx_tail!=rx_head) { c=rx_buf[rx_tail]; rx_tail=(rx_tail+1U)&RX_MASK; have=true; }
        INTCONbits.GIE=1;
        if(error || stop) {
            tx_tail=tx_head; parser_reset();
            if(error) { fault(); text("UART ERROR: STOP\r\n"); }
            else if(!command('!')) fault();
        } else if(have) {
            if(!receive_byte(c)) fault();
        }
        service_tick(); tx_service();
        if(!ready && due(now_ms(),last_retry,1000U)) {
            last_retry=now_ms(); i2c_init();
            if(pca_init()) { ready=true; stop_warning=false; keep(); text("PCA9685 READY\r\n"); status(); }
            else fault();
        }
        attitude_service(); attitude_report_service();
    }
}
