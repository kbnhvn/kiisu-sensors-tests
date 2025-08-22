#include <furi.h>
#include <furi_hal.h>
#include <furi_hal_i2c.h>
#include <furi_hal_resources.h> // gpio_ext_pc0 / gpio_ext_pc1 (I2C3 pins)
#include <gui/gui.h>
#include <input/input.h>
#include <stdio.h>

/* I2C3 external bus on PC0/PC1 */
#define I2C_BUS    (&furi_hal_i2c_handle_external)

/* SHTC3 address:
 *  - 7-bit: 0x70 (what your scanner prints)
 *  - 8-bit write/read: 0xE0 / 0xE1
 * Flipper HAL helpers here use the 8-bit form in tx/rx.
 */
#define SHTC3_ADDR 0xE0   // 8-bit address (write), matches 7-bit 0x70

/* SHTC3 commands (big-endian) */
#define CMD_WAKE               0x3517
#define CMD_SLEEP              0xB098
#define CMD_SOFT_RESET         0x805D
#define CMD_READ_ID            0xEFC8
#define CMD_MEAS_TF_NOSTRETCH  0x7866  // temp first, no clock stretching

/* CRC8 (polynomial 0x31, init 0xFF) for SHTC3 */
static uint8_t crc8(const uint8_t* d, size_t n){
    uint8_t c=0xFF;
    for(size_t i=0;i<n;i++){
        c ^= d[i];
        for(uint8_t b=0;b<8;b++){
            c = (c & 0x80) ? (uint8_t)((c<<1) ^ 0x31) : (uint8_t)(c<<1);
        }
    }
    return c;
}

/* Send a 16-bit command (MSB first) */
static bool tx_cmd(uint16_t cmd){
    uint8_t b[2] = { (uint8_t)(cmd >> 8), (uint8_t)(cmd & 0xFF) };
    return furi_hal_i2c_tx(I2C_BUS, SHTC3_ADDR, b, 2, 500);
}

/* Optional: read 16-bit ID with CRC check */
static bool read_id(uint16_t* out){
    uint8_t rx[3]={0};
    if(!tx_cmd(CMD_READ_ID)) return false;
    furi_delay_ms(5);
    if(!furi_hal_i2c_rx(I2C_BUS, SHTC3_ADDR, rx, 3, 500)) return false;
    if(crc8(rx,2)!=rx[2]) return false;
    if(out) *out = ((uint16_t)rx[0]<<8)|rx[1];
    return true;
}

/* One measurement (Temp first) + CRC checks */
static bool measure(float* t,float* h){
    uint8_t rx[6]={0};
    if(!tx_cmd(CMD_MEAS_TF_NOSTRETCH)) return false;
    furi_delay_ms(30); // datasheet: typical 12.1ms; be generous
    if(!furi_hal_i2c_rx(I2C_BUS, SHTC3_ADDR, rx, 6, 600)) return false;
    if(crc8(&rx[0],2)!=rx[2] || crc8(&rx[3],2)!=rx[5]) return false;

    uint16_t rt=((uint16_t)rx[0]<<8)|rx[1];
    uint16_t rh=((uint16_t)rx[3]<<8)|rx[4];

    if(t) *t = -45.0f + (175.0f*(float)rt)/65535.0f;
    if(h) *h = (100.0f*(float)rh)/65535.0f;
    return true;
}

typedef struct {
    Gui* gui; ViewPort* vp;
    bool exit;
    bool inited;
    uint16_t id;
    float t, h;       // last raw reading
    float ema_t, ema_h; // filtered
} App;

/* Small header with title */
static void header(Canvas* c, const char* title){
    canvas_set_font(c, FontSecondary);
    canvas_draw_str(c, 4, 10, title);
    canvas_draw_line(c, 0, 13, 127, 13);
}

/* Init SHTC3: WAKE -> SOFT RESET -> WAKE -> (optional READ_ID)
 * Note: we acquire/release the bus around I2C transfers. */
static void init_sensor(App* a){
    uint16_t id=0; bool ok=true;
    furi_hal_i2c_acquire(I2C_BUS);
    ok &= tx_cmd(CMD_WAKE);        furi_delay_ms(2);
    ok &= tx_cmd(CMD_SOFT_RESET);  furi_delay_ms(2);
    ok &= tx_cmd(CMD_WAKE);        furi_delay_ms(2);
    (void)read_id(&id); // optional, ignore result
    furi_hal_i2c_release(I2C_BUS);
    a->inited = ok;
}

/* Take one measurement + SLEEP; update EMA */
static void take_measure(App* a){
    float t,h;
    furi_hal_i2c_acquire(I2C_BUS);
    bool ok = measure(&t,&h);
    (void)tx_cmd(CMD_SLEEP); // don't fail app if sleep NACKs
    furi_hal_i2c_release(I2C_BUS);

    if(ok){
        const float alpha=0.2f; // EMA smoothing
        a->ema_t = a->ema_t*(1.f-alpha) + t*alpha;
        a->ema_h = a->ema_h*(1.f-alpha) + h*alpha;
        a->t=t; a->h=h;
    }
}

/* UI drawing */
static void draw(Canvas* c, void* ctx){
    App* a=ctx;
    canvas_clear(c);
    header(c, "Kiisu Temp/Hum+");

    canvas_set_font(c, FontPrimary);
    char ln[32];
    if(!a->inited){
        canvas_draw_str_aligned(c, 64, 34, AlignCenter, AlignCenter, "Init failed");
        canvas_set_font(c, FontSecondary);
        canvas_draw_str_aligned(c, 64, 54, AlignCenter, AlignCenter, "Check I2C3 pull-ups");
        return;
    }
    snprintf(ln,sizeof(ln),"%.2f C",(double)a->ema_t);
    canvas_draw_str_aligned(c, 64, 34, AlignCenter, AlignCenter, ln);
    snprintf(ln,sizeof(ln),"%.1f %%RH",(double)a->ema_h);
    canvas_draw_str_aligned(c, 64, 54, AlignCenter, AlignCenter, ln);
}

/* Back = quit; OK = immediate refresh */
static void input_cb(InputEvent* e, void* ctx){
    App* a=ctx;
    if((e->type==InputTypeShort || e->type==InputTypePress) && e->key==InputKeyBack) a->exit=true;
    if(e->type==InputTypePress && e->key==InputKeyOk) take_measure(a);
}

/* Main entry */
int32_t kiisu_temp_hum_main(void* p){
    UNUSED(p);
    App a = {0};

    a.gui = furi_record_open(RECORD_GUI);
    a.vp  = view_port_alloc();
    view_port_draw_callback_set(a.vp, draw, &a);
    view_port_input_callback_set(a.vp, input_cb, &a);
    gui_add_view_port(a.gui, a.vp, GuiLayerFullscreen);

    /* Ensure internal pull-ups on I2C3 (PC0=SCL, PC1=SDA) */
    furi_hal_gpio_init_ex(&gpio_ext_pc0, GpioModeAltFunctionOpenDrain, GpioPullUp, GpioSpeedLow, GpioAltFn4I2C3);
    furi_hal_gpio_init_ex(&gpio_ext_pc1, GpioModeAltFunctionOpenDrain, GpioPullUp, GpioSpeedLow, GpioAltFn4I2C3);

    init_sensor(&a);

    /* Prime EMA with a first reading if possible */
    take_measure(&a);
    a.ema_t = a.t;
    a.ema_h = a.h;

    while(!a.exit){
        take_measure(&a);
        view_port_update(a.vp);
        furi_delay_ms(1000);
    }

    gui_remove_view_port(a.gui, a.vp);
    view_port_free(a.vp);
    furi_record_close(RECORD_GUI);
    return 0;
}
