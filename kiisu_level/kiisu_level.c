#include <furi.h>
#include <furi_hal.h>
#include <furi_hal_i2c.h>
#include <furi_hal_resources.h> // for gpio_ext_pc0/gpio_ext_pc1
#include <gui/gui.h>
#include <input/input.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define I2C_BUS   (&furi_hal_i2c_handle_external) // I2C3
#define ACC_ADDR  0x32   // LSM303AGR accelerometer (8-bit Kiisu FW)

#define WHO_AM_I_A   0x0F
#define CTRL_REG1_A  0x20
#define CTRL_REG2_A  0x21
#define CTRL_REG4_A  0x23
#define OUT_X_L_A    0x28

#define LEVEL_LENGTH  88
#define LEVEL_HEIGHT  12
#define BUBBLE_RADIUS 6

// ---------- Axis mapping (adjust to your board if needed) ----------
#define ACC_SWAP_XY   1   // 1 = swap X<->Y
#define ACC_INVERT_X  0
#define ACC_INVERT_Y  0

typedef enum { Screen_Main=0, Screen_Menu=1 } Screen;
typedef enum { SensHigh=0, SensMedium=1, SensLow=2 } Sens;

typedef struct {
    Gui* gui; ViewPort* vp;
    bool exit;

    // UI
    Screen screen;
    int menu_idx; // 0=Recalibrate, 1=Sensitivity, 2=Quit
    Sens sens;
    char  top_line[48];

    // Calib
    bool calibrated;
    int16_t offx, offy, offz;

    // Displayed angles
    float angx, angy;

    // EMA + deadband
    float ema_x, ema_y;
    float alpha;
    float deadband_deg;

} App;

// ---- I2C helpers ----
static bool r8(uint8_t reg, uint8_t* v){ return furi_hal_i2c_read_reg_8(I2C_BUS, ACC_ADDR, reg, v, 400); }
static bool w8(uint8_t reg, uint8_t v){ return furi_hal_i2c_write_reg_8(I2C_BUS, ACC_ADDR, reg, v, 400); }

// ---- Axis mapping helper ----
static inline void acc_apply_mapping(int16_t* x, int16_t* y) {
    int16_t X = *x, Y = *y;
#if ACC_SWAP_XY
    int16_t t = X; X = Y; Y = t;
#endif
#if ACC_INVERT_X
    X = -X;
#endif
#if ACC_INVERT_Y
    Y = -Y;
#endif
    *x = X; *y = Y;
}

// ---- Header ----
static void header(Canvas* c, const char* title, const char* right){
    canvas_set_font(c, FontSecondary);
    canvas_draw_str(c, 4, 10, title);
    canvas_draw_line(c, 0, 13, 127, 13);
    if(right) canvas_draw_str_aligned(c,124,10,AlignRight,AlignBottom,right);
}

// ---- ACC init ----
static void acc_init(char* topline, size_t n){
    uint8_t who=0;
    furi_hal_i2c_acquire(I2C_BUS);
    bool ok = r8(WHO_AM_I_A, &who) && (who==0x33);
    w8(CTRL_REG2_A, 0x00);
    w8(CTRL_REG1_A, 0x57); // 50Hz, XYZ enable
    w8(CTRL_REG4_A, 0x80); // BDU=1
    furi_hal_i2c_release(I2C_BUS);
    snprintf(topline, n, "ACC WHO=0x%02X %s", who, (ok?"OK":"(?)"));
}

// ---- Read raw ----
static bool acc_read_xyz(int16_t* ax, int16_t* ay, int16_t* az) {
    uint8_t b;
    uint8_t xl, xh, yl, yh, zl, zh;

    if(!r8(OUT_X_L_A + 0, &b)) return false;
    xl = b;
    if(!r8(OUT_X_L_A + 1, &b)) return false;
    xh = b;
    if(!r8(OUT_X_L_A + 2, &b)) return false;
    yl = b;
    if(!r8(OUT_X_L_A + 3, &b)) return false;
    yh = b;
    if(!r8(OUT_X_L_A + 4, &b)) return false;
    zl = b;
    if(!r8(OUT_X_L_A + 5, &b)) return false;
    zh = b;

    *ax = (int16_t)((xh << 8) | xl);
    *ay = (int16_t)((yh << 8) | yl);
    *az = (int16_t)((zh << 8) | zl);
    return true;
}

// ---- Sensitivity -> alpha & deadband ----
static void apply_sensitivity(App* a){
    switch(a->sens){
        case SensHigh:   a->alpha = 0.30f; a->deadband_deg = 0.10f; break; // very responsive
        case SensMedium: a->alpha = 0.18f; a->deadband_deg = 0.20f; break; // balanced (default)
        case SensLow:    a->alpha = 0.08f; a->deadband_deg = 0.35f; break; // ultra stable
    }
}

// ---- Calib ----
static void level_calibrate(App* a){
    int32_t sx=0,sy=0,sz=0; int n=0;
    for(int i=0;i<90;i++){
        int16_t rx,ry,rz;
        furi_hal_i2c_acquire(I2C_BUS);
        bool ok = acc_read_xyz(&rx,&ry,&rz);
        furi_hal_i2c_release(I2C_BUS);
        if(ok){
            acc_apply_mapping(&rx, &ry); // <-- apply mapping during calibration samples
            sx+=rx; sy+=ry; sz+=rz; n++;
        }
        furi_delay_ms(6);
    }
    if(n){
        a->offx=sx/n; a->offy=sy/n; a->offz=(sz/n)-1000;
        a->calibrated=true;
        a->ema_x=a->ema_y=0;
        a->angx=a->angy=0;
    }
}

// ---- Update (EMA + deadband) ----
static void level_update(App* a){
    int16_t rx,ry,rz;
    furi_hal_i2c_acquire(I2C_BUS);
    bool ok = acc_read_xyz(&rx,&ry,&rz);
    furi_hal_i2c_release(I2C_BUS);
    if(!ok) return;

    // Apply board mapping BEFORE offsets/angles
    acc_apply_mapping(&rx, &ry);

    float ax=rx-a->offx, ay=ry-a->offy, az=rz-a->offz;

    // raw angles
    float nx = atan2f(ay, sqrtf(ax*ax+az*az))*180.0f/M_PI;          // X tilt
    float ny = atan2f(-ax, sqrtf(ay*ay+az*az))*180.0f/M_PI;         // Y tilt

    // deadband: ignore tiny changes (anti jitter)
    float dx = nx - a->ema_x;
    float dy = ny - a->ema_y;
    if(fabsf(dx) < a->deadband_deg) nx = a->ema_x;
    if(fabsf(dy) < a->deadband_deg) ny = a->ema_y;

    // EMA
    a->ema_x = a->ema_x*(1.f-a->alpha) + nx*a->alpha;
    a->ema_y = a->ema_y*(1.f-a->alpha) + ny*a->alpha;

    a->angx = a->ema_x;
    a->angy = a->ema_y;
}

// ---- UI ----
static void draw_main(Canvas* c, App* a){
    header(c, "Kiisu Level+", a->top_line);

    if(!a->calibrated){
        canvas_set_font(c, FontPrimary);
        canvas_draw_str_aligned(c,64,34,AlignCenter,AlignCenter,"OK = Calibrate");
        canvas_set_font(c, FontSecondary);
        canvas_draw_str_aligned(c,64,58,AlignCenter,AlignBottom,"Back = Quit");
        return;
    }

    int x0=(128-LEVEL_LENGTH)/2;

    // Horizontal bubble (Y)
    canvas_draw_frame(c, x0, 22, LEVEL_LENGTH, LEVEL_HEIGHT);
    canvas_draw_line(c, 64, 22, 64, 22+LEVEL_HEIGHT);
    int px = (int)(a->angy/30.0f*(LEVEL_LENGTH/2 - BUBBLE_RADIUS));
    if(px >  (LEVEL_LENGTH/2 - BUBBLE_RADIUS)) px =  (LEVEL_LENGTH/2 - BUBBLE_RADIUS);
    if(px < -(LEVEL_LENGTH/2 - BUBBLE_RADIUS)) px = -(LEVEL_LENGTH/2 - BUBBLE_RADIUS);
    canvas_draw_disc(c, 64+px, 22+LEVEL_HEIGHT/2, BUBBLE_RADIUS);

    // Vertical bubble (X represented horizontally)
    canvas_draw_frame(c, x0, 42, LEVEL_LENGTH, LEVEL_HEIGHT);
    canvas_draw_line(c, 64, 42, 64, 42+LEVEL_HEIGHT);
    px = (int)(a->angx/30.0f*(LEVEL_LENGTH/2 - BUBBLE_RADIUS));
    if(px >  (LEVEL_LENGTH/2 - BUBBLE_RADIUS)) px =  (LEVEL_LENGTH/2 - BUBBLE_RADIUS);
    if(px < -(LEVEL_LENGTH/2 - BUBBLE_RADIUS)) px = -(LEVEL_LENGTH/2 - BUBBLE_RADIUS);
    canvas_draw_disc(c, 64+px, 42+LEVEL_HEIGHT/2, BUBBLE_RADIUS);

    char buf[40];
    canvas_set_font(c, FontSecondary);
    snprintf(buf,sizeof(buf),"X:%5.1f  Y:%5.1f",(double)a->angx,(double)a->angy);
    canvas_draw_str_aligned(c,64,62,AlignCenter,AlignBottom,buf);

    canvas_draw_str(c, 4, 62, "OK=Menu  Back=Quit");
}

static const char* sens_name(Sens s){
    if(s==SensHigh) return "High";
    if(s==SensMedium) return "Medium";
    return "Low";
}

static void draw_menu(Canvas* c, App* a){
    header(c, "Settings", NULL);
    canvas_set_font(c, FontSecondary);

    canvas_draw_str(c, 10, 28, a->menu_idx==0?"> Recalibrate":"  Recalibrate");

    char ln[32];
    snprintf(ln,sizeof(ln),"%s %s","  Sensitivity:", sens_name(a->sens));
    if(a->menu_idx==1) ln[0]='>';
    canvas_draw_str(c, 10, 44, ln);

    canvas_draw_str(c, 10, 60, a->menu_idx==2?"> Quit":"  Quit");
}

static void draw(Canvas* c, void* ctx){
    App* a=ctx;
    canvas_clear(c);
    if(a->screen==Screen_Main) draw_main(c, a);
    else draw_menu(c, a);
}

// ---- Input ----
static void input_cb(InputEvent* e, void* ctx){
    App* a=ctx;
    if((e->type==InputTypeShort || e->type==InputTypePress) && e->key==InputKeyBack){
        if(a->screen==Screen_Main) a->exit=true;
        else a->screen=Screen_Main;
        return;
    }
    if(e->type==InputTypePress && e->key==InputKeyOk){
        if(a->screen==Screen_Main){
            a->screen=Screen_Menu;
        } else {
            if(a->menu_idx==0){ // Recalibrate
                a->calibrated=false; level_calibrate(a); a->screen=Screen_Main;
            } else if(a->menu_idx==1){ // Sensitivity cycle
                if(a->sens==SensHigh) a->sens=SensMedium;
                else if(a->sens==SensMedium) a->sens=SensLow;
                else a->sens=SensHigh;
                apply_sensitivity(a);
            } else if(a->menu_idx==2){ // Quit
                a->exit=true;
            }
        }
        return;
    }
    if(a->screen==Screen_Menu && (e->type==InputTypeShort||e->type==InputTypeRepeat)){
        if(e->key==InputKeyUp   && a->menu_idx>0) a->menu_idx--;
        if(e->key==InputKeyDown && a->menu_idx<2) a->menu_idx++;
    }
}

// ---- Main ----
int32_t kiisu_level_main(void* p){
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

    // Default sensitivity + HW init
    a.sens=SensMedium; apply_sensitivity(&a);
    acc_init(a.top_line, sizeof(a.top_line));
    level_calibrate(&a);

    while(!a.exit){
        if(a.screen==Screen_Main){
            level_update(&a);
        }
        view_port_update(a.vp);
        furi_delay_ms(50);
    }
    gui_remove_view_port(a.gui, a.vp);
    view_port_free(a.vp);
    furi_record_close(RECORD_GUI);
    return 0;
}
