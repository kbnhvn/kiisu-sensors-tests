#include <furi.h>
#include <furi_hal.h>
#include <furi_hal_i2c.h>
#include <furi_hal_resources.h> // for gpio_ext_pc0/gpio_ext_pc1
#include <gui/gui.h>
#include <input/input.h>
#include <math.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>

#define I2C_BUS   (&furi_hal_i2c_handle_external) // I2C3 PC0/PC1
#define MAG_ADDR  0x3C   // LSM303AGR magnetometer (8-bit addr, Kiisu FW)

#define WHO_AM_I_M 0x4F  // expected 0x40
#define CFG_A_M    0x60
#define CFG_B_M    0x61
#define CFG_C_M    0x62
#define OUTX_L_M   0x68

// ---------- Axis mapping (adjust to your board if needed) ----------
#define MAG_SWAP_XY   1   // 1 = swap X<->Y, 0 = keep as-is
#define MAG_INVERT_X  0   // 1 = X = -X
#define MAG_INVERT_Y  1   // 1 = Y = -Y

typedef enum { Screen_Main=0, Screen_Menu=1, Screen_FullCal=2 } Screen;

typedef struct {
    Gui* gui; ViewPort* vp;
    bool exit;

    // UI
    Screen screen;
    int menu_idx; // 0=Rapide, 1=Complete
    char top_line[48];

    // Heading (displayed)
    float heading_deg;

    // Circular EMA (smooth cos/sin to avoid 359°->0° jump)
    bool ema_init;
    float ema_c; // smoothed cos
    float ema_s; // smoothed sin

    // Calibration
    float off_x, off_y;
    float scale_x, scale_y;

    // Full calibration (min/max)
    bool cal_running;
    uint32_t cal_start_ms;
    int16_t min_x, max_x, min_y, max_y;
} App;

// ---- I2C helpers ----
static bool r8(uint8_t reg, uint8_t* v){ return furi_hal_i2c_read_reg_8(I2C_BUS, MAG_ADDR, reg, v, 400); }
static bool w8(uint8_t reg, uint8_t v){ return furi_hal_i2c_write_reg_8(I2C_BUS, MAG_ADDR, reg, v, 400); }

// ---- Axis mapping helper ----
static inline void mag_apply_mapping(int16_t* x, int16_t* y) {
    int16_t X = *x, Y = *y;
#if MAG_SWAP_XY
    int16_t t = X; X = Y; Y = t;
#endif
#if MAG_INVERT_X
    X = -X;
#endif
#if MAG_INVERT_Y
    Y = -Y;
#endif
    *x = X; *y = Y;
}

// ---- Device init ----
static void mag_init(char* topline, size_t n){
    uint8_t who=0; bool ok;
    furi_hal_i2c_acquire(I2C_BUS);
    ok = r8(WHO_AM_I_M,&who);
    // Safe config
    w8(CFG_A_M,0x8C); // TEMP_EN=1, ODR=10Hz
    w8(CFG_B_M,0x02); // OFF_CANC=1
    w8(CFG_C_M,0x10); // BDU=1
    furi_hal_i2c_release(I2C_BUS);
    snprintf(topline, n, "MAG WHO=0x%02X %s", who, (ok && who==0x40)?"OK":"(?)");
}

// ---- Read raw ----
static bool mag_read_raw(int16_t* mx, int16_t* my) {
    uint8_t b;
    uint8_t xl, xh, yl, yh;

    if(!r8(OUTX_L_M + 0, &b)) return false;
    xl = b;
    if(!r8(OUTX_L_M + 1, &b)) return false;
    xh = b;
    if(!r8(OUTX_L_M + 2, &b)) return false;
    yl = b;
    if(!r8(OUTX_L_M + 3, &b)) return false;
    yh = b;

    // Read Z to complete the 6-byte burst (not used here, but keeps status sane)
    if(!r8(OUTX_L_M + 4, &b)) return false;
    if(!r8(OUTX_L_M + 5, &b)) return false;

    *mx = (int16_t)((xh << 8) | xl);
    *my = (int16_t)((yh << 8) | yl);
    return true;
}

// ---- Calibrations ----
static void calib_quick(App* a){
    int16_t mx,my;
    furi_hal_i2c_acquire(I2C_BUS);
    bool ok = mag_read_raw(&mx,&my);
    furi_hal_i2c_release(I2C_BUS);
    if(ok){
        mag_apply_mapping(&mx, &my);   // apply mapping for correct offsets
        a->off_x=mx; a->off_y=my;
        a->scale_x=1.f; a->scale_y=1.f;
        a->ema_init=false; // re-prime EMA next update
    }
}

static void fullcal_start(App* a){
    a->cal_running=true;
    a->cal_start_ms=furi_get_tick();
    a->min_x= a->min_y= INT16_MAX;
    a->max_x= a->max_y= INT16_MIN;
    a->ema_init=false; // will re-prime after finish
}

static void fullcal_update(App* a) {
    int16_t mx, my;
    furi_hal_i2c_acquire(I2C_BUS);
    bool ok = mag_read_raw(&mx, &my);
    furi_hal_i2c_release(I2C_BUS);
    if(!ok) return;

    mag_apply_mapping(&mx, &my); // map before min/max

    if(mx < a->min_x) a->min_x = mx;
    if(mx > a->max_x) a->max_x = mx;
    if(my < a->min_y) a->min_y = my;
    if(my > a->max_y) a->max_y = my;

    if(furi_get_tick() - a->cal_start_ms > 8000) {
        a->off_x = (a->min_x + a->max_x) * 0.5f;
        a->off_y = (a->min_y + a->max_y) * 0.5f;

        float span_x = (float)(a->max_x - a->min_x);
        float span_y = (float)(a->max_y - a->min_y);
        a->scale_x = (span_x > 1.f) ? (2.f / span_x) : 1.f; // normalize to ~[-1..1]
        a->scale_y = (span_y > 1.f) ? (2.f / span_y) : 1.f;

        a->cal_running = false;
        a->screen = Screen_Main;
        a->ema_init = false; // re-prime EMA
    }
}

// ---- Update heading + circular EMA ----
static void compass_update(App* a){
    int16_t mx,my;
    furi_hal_i2c_acquire(I2C_BUS);
    bool ok = mag_read_raw(&mx,&my);
    furi_hal_i2c_release(I2C_BUS);
    if(!ok) return;

    mag_apply_mapping(&mx, &my);

    float cx=(mx - a->off_x)*a->scale_x;
    float cy=(my - a->off_y)*a->scale_y;

    // raw angle (deg)
    float ang = atan2f(cy, cx) * 180.0f / M_PI;
    if(ang<0) ang += 360.0f;

    // circular EMA: smooth cos/sin then convert back
    const float alpha = 0.20f; // smaller = smoother
    float rad = ang * (float)M_PI / 180.0f;
    float c = cosf(rad), s = sinf(rad);

    if(!a->ema_init){
        a->ema_c = c;
        a->ema_s = s;
        a->ema_init = true;
    } else {
        a->ema_c = (1.f - alpha)*a->ema_c + alpha*c;
        a->ema_s = (1.f - alpha)*a->ema_s + alpha*s;
        float norm = sqrtf(a->ema_c*a->ema_c + a->ema_s*a->ema_s);
        if(norm > 1e-6f){ a->ema_c /= norm; a->ema_s /= norm; }
    }

    float filt_rad = atan2f(a->ema_s, a->ema_c);
    float filt_deg = filt_rad * 180.0f / (float)M_PI;
    if(filt_deg < 0) filt_deg += 360.0f;

    a->heading_deg = filt_deg;
}

// ---- UI helpers ----
static void header(Canvas* c, const char* title, const char* right){
    canvas_set_font(c, FontSecondary);
    canvas_draw_str(c, 4, 10, title);
    canvas_draw_line(c, 0, 13, 127, 13);
    if(right) canvas_draw_str_aligned(c,124,10,AlignRight,AlignBottom,right);
}

static const char* cardinal(float deg){
    static const char* dirs[]={"N","NE","E","SE","S","SW","W","NW"};
    int idx = (int)((deg+22.5f)/45.0f) & 7;
    return dirs[idx];
}

// ---- Draw screens ----
static void draw_main(Canvas* c, App* a){
    header(c, "Kiisu Compass+", a->top_line);

    // Dial
    canvas_draw_circle(c, 64, 36, 24);
    canvas_draw_line(c,64,12,64,16);
    canvas_draw_line(c,64,56,64,60);
    canvas_draw_line(c,40,36,44,36);
    canvas_draw_line(c,84,36,88,36);
    canvas_draw_circle(c,64,36,2);

    // Needle (to North)
    float rad = (a->heading_deg - 90.0f) * (float)M_PI / 180.0f;
    int nx = 64 + (int)(cosf(rad) * 18);
    int ny = 36 + (int)(sinf(rad) * 18);
    canvas_draw_line(c, 64, 36, nx, ny);

    // Angle + cardinal text
    char buf[28];
    snprintf(buf,sizeof(buf),"%s  %.1f°", cardinal(a->heading_deg), (double)a->heading_deg);
    canvas_set_font(c, FontSecondary);
    canvas_draw_str_aligned(c, 64, 62, AlignCenter, AlignBottom, buf);

    canvas_draw_str(c, 4, 62, "OK=Menu  Back=Quit");
}

static void draw_menu(Canvas* c, App* a){
    header(c, "Calibration", NULL);
    canvas_set_font(c, FontSecondary);
    canvas_draw_str(c, 10, 30, a->menu_idx==0?"> Quick (offset)":"  Quick (offset)");
    canvas_draw_str(c, 10, 46, a->menu_idx==1?"> Full (8s)     ":"  Full (8s)     ");
    canvas_draw_str_aligned(c, 64, 62, AlignCenter, AlignBottom, "Up/Down=Select  OK=Start  Back=Return");
}

static void draw_fullcal(Canvas* c, App* a){
    header(c, "Full calibration", NULL);
    canvas_set_font(c, FontSecondary);
    canvas_draw_str(c, 8, 30, "Rotate in all orientations...");
    // progress bar (0..8s)
    uint32_t ms = furi_get_tick() - a->cal_start_ms; if(ms>8000) ms=8000;
    int w = (int)((ms/8000.0f)*116);
    canvas_draw_frame(c, 6, 44, 116, 10);
    if(w>0) canvas_draw_box(c, 6, 44, w, 10);
    canvas_draw_str_aligned(c, 64, 62, AlignCenter, AlignBottom, "Back=Cancel");
}

static void draw(Canvas* c, void* ctx){
    App* a=ctx;
    canvas_clear(c);
    if(a->screen==Screen_Main)      draw_main(c, a);
    else if(a->screen==Screen_Menu) draw_menu(c, a);
    else                            draw_fullcal(c, a);
}

// ---- Input ----
static void input_cb(InputEvent* e, void* ctx){
    App* a=ctx;
    if((e->type==InputTypeShort || e->type==InputTypePress) && e->key==InputKeyBack){
        if(a->screen==Screen_Main) a->exit=true;
        else { a->screen=Screen_Main; a->cal_running=false; }
        return;
    }
    if(e->type==InputTypePress && e->key==InputKeyOk){
        if(a->screen==Screen_Main){ a->screen=Screen_Menu; }
        else if(a->screen==Screen_Menu){
            if(a->menu_idx==0){ calib_quick(a); a->screen=Screen_Main; }
            else { fullcal_start(a); a->screen=Screen_FullCal; }
        }
        return;
    }
    if(a->screen==Screen_Menu && (e->type==InputTypeShort||e->type==InputTypeRepeat)){
        if(e->key==InputKeyUp   && a->menu_idx>0) a->menu_idx--;
        if(e->key==InputKeyDown && a->menu_idx<1) a->menu_idx++;
    }
}

// ---- Main ----
int32_t kiisu_compass_main(void* p){
    UNUSED(p);
    App a={0};
    a.gui=furi_record_open(RECORD_GUI);
    a.vp=view_port_alloc();
    view_port_draw_callback_set(a.vp, draw, &a);
    view_port_input_callback_set(a.vp, input_cb, &a);
    gui_add_view_port(a.gui, a.vp, GuiLayerFullscreen);

    // Ensure internal pull-ups on I2C3 (PC0=SCL, PC1=SDA)
    furi_hal_gpio_init_ex(&gpio_ext_pc0, GpioModeAltFunctionOpenDrain, GpioPullUp, GpioSpeedLow, GpioAltFn4I2C3);
    furi_hal_gpio_init_ex(&gpio_ext_pc1, GpioModeAltFunctionOpenDrain, GpioPullUp, GpioSpeedLow, GpioAltFn4I2C3);

    mag_init(a.top_line, sizeof(a.top_line));
    a.off_x=a.off_y=0.f; a.scale_x=a.scale_y=1.f;
    a.screen=Screen_Main;
    a.ema_init=false;

    while(!a.exit){
        if(a.screen==Screen_FullCal && a.cal_running) fullcal_update(&a);
        if(a.screen==Screen_Main) compass_update(&a);
        view_port_update(a.vp);
        furi_delay_ms(60);
    }
    gui_remove_view_port(a.gui, a.vp);
    view_port_free(a.vp);
    furi_record_close(RECORD_GUI);
    return 0;
}
