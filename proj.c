/*
 * 기울기 방향 표시기 (Raspberry Pi 4 + wiringPi)
 *
 *  - 가속도센서 : ADXL345 (I2C 0x53)
 *  - LCD        : 16x2 문자 LCD + PCF8574 I2C 백팩 (0x27, 안 되면 0x3F)
 *  - LED 8개    : softPwm 으로 밝기 제어 (N, NE, E, SE, S, SW, W, NW)
 *  - KEY 1개    : 누를 때마다 LED 8개를 켜기/끄기 토글 (LED 를 꺼도 LCD 는 계속 표시)
 *
 * ======================= 배선 (GPIO 는 BCM 번호, 괄호는 물리 핀 번호) =======================
 *
 *  [ADXL345 가속도센서]                 [16x2 LCD I2C 백팩]
 *    VCC -> 3.3V        (1번 핀)          VCC -> 5V          (2번 핀)
 *    GND -> GND         (6번 핀)          GND -> GND         (9번 핀)
 *    SDA -> GPIO2 / SDA (3번 핀)          SDA -> GPIO2 / SDA (3번 핀, 센서와 공유)
 *    SCL -> GPIO3 / SCL (5번 핀)          SCL -> GPIO3 / SCL (5번 핀, 센서와 공유)
 *    CS  -> 3.3V        (I2C 모드 선택, 비워두면 인식 안 될 수 있음)
 *    SDO -> GND         (I2C 주소 0x53)
 *
 *  [LED 8개]  GPIO -> 220옴 저항 -> LED 긴 다리(+), 짧은 다리(-) -> GND
 *    N  : GPIO17 (11번 핀)          S  : GPIO6  (31번 핀)
 *    NE : GPIO27 (13번 핀)          SW : GPIO13 (33번 핀)
 *    E  : GPIO22 (15번 핀)          W  : GPIO19 (35번 핀)
 *    SE : GPIO5  (29번 핀)          NW : GPIO26 (37번 핀)
 *
 *  [KEY]  한쪽 -> GPIO21 (40번 핀), 다른 쪽 -> GND (39번 핀)   (내부 풀업 사용, 저항 불필요)
 *
 *  ※ 배선 후 'i2cdetect -y 1' 에서 53(센서), 27 또는 3f(LCD)가 보여야 한다.
 *  ※ 핀을 바꾸려면 아래 LED_PINS[], KEY_PIN 값을 수정한다.
 *
 * 방향 정의
 *  - 센서를 평평하게 두면 z축이 중력 방향.
 *  - 센서의 +x 쪽이 북(N, 0도), 시계 방향으로 NE(45) E(90) ... NW(315).
 *  - "기울어진 방향" = 아래로 내려간 쪽. 그쪽 LED가 가장 밝고, 반대쪽이 가장 어둡다.
 *
 * 빌드 : make proj      (또는 gcc -O2 -Wall -o proj proj.c -lwiringPi -lm -lpthread)
 * 실행 : ./proj         (LCD 주소가 0x3F 면 ./proj 0x3f)
 *        실행하면 테스트 메뉴가 나온다.
 *          1. LED 테스트   2. KEY 테스트   3. LCD 테스트   4. 가속도센서 테스트
 *          5. 기울기 방향 표시 실행 (본 프로그램)          0. 종료
 *        각 테스트/실행 중에는 Enter 를 누르면 메뉴로 돌아가고, Ctrl+C 는 프로그램 종료.
 */
#define _DEFAULT_SOURCE /* M_PI, sigaction, select 등을 엄격한 C 표준 모드에서도 쓰기 위해 */
#include <math.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <unistd.h>

#include <softPwm.h>
#include <wiringPi.h>
#include <wiringPiI2C.h>

/* M_PI 는 C 표준이 아니라서 -std=c11 등에서는 정의되지 않을 수 있다 */
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ============================ 핀 설정 (BCM 번호) ============================ */
/* 인덱스 0~7 = N, NE, E, SE, S, SW, W, NW 순서 (45도 간격, 시계 방향) */
static const int LED_PINS[8] = {17, 27, 22, 5, 6, 13, 19, 26};
#define KEY_PIN 21 /* 버튼 한쪽은 GPIO21, 다른 쪽은 GND (내부 풀업 사용) */

/* ============================ 동작 파라미터 ============================ */
#define PWM_RANGE 100      /* softPwm 범위 0~100 */
#define PWM_MIN 3          /* 반대 방향(가장 어두운) LED 밝기. 0이면 완전히 꺼짐 */
#define PWM_MAX 100        /* 기울어진 쪽 LED 최대 밝기 */
#define TILT_FULL_DEG 30.0 /* 이 각도 이상 기울이면 밝기 차이가 최대 */
#define LEVEL_ENTER 5.0    /* 이 각도 미만이면 "수평(LEVEL)"으로 판정 */
#define LEVEL_EXIT 8.0     /* 수평 상태에서 이 각도를 넘어야 방향 표시 시작 (히스테리시스) */
#define SECTOR_HYST 6.0    /* 8방향 경계에서 깜빡임 방지용 여유 각도 */
#define EMA_ALPHA 0.25     /* 저역통과 필터 계수 (작을수록 부드럽고 느림) */
#define LOOP_MS 20         /* 메인 루프 주기 (50Hz) */
#define GAMMA 2.2          /* 사람 눈 밝기 보정 */

/* 보드를 붙인 방향이 다르면 아래 부호로 맞춘다 (시연 전 확인 방법은 README 참고) */
#define FLIP_NS 0 /* 1이면 N <-> S 반전 */
#define FLIP_EW 0 /* 1이면 E <-> W 반전 */

/* ============================ ADXL345 ============================ */
#define ADXL_ADDR 0x53
#define ADXL_DEVID 0x00 /* 항상 0xE5 */
#define ADXL_BW_RATE 0x2C
#define ADXL_POWER_CTL 0x2D
#define ADXL_DATA_FORMAT 0x31
#define ADXL_DATAX0 0x32
#define ADXL_LSB_G 0.0039 /* FULL_RES 모드: 3.9 mg/LSB */

static int adxl_fd = -1;

static int adxl_init(void)
{
    adxl_fd = wiringPiI2CSetup(ADXL_ADDR);
    if (adxl_fd < 0)
        return -1;

    int id = wiringPiI2CReadReg8(adxl_fd, ADXL_DEVID);
    if (id != 0xE5)
    {
        fprintf(stderr, "ADXL345 not found (DEVID=0x%02X, expected 0xE5)\n", id & 0xFF);
        close(adxl_fd);
        adxl_fd = -1;
        return -1;
    }
    wiringPiI2CWriteReg8(adxl_fd, ADXL_POWER_CTL, 0x00);   /* standby 후 설정 */
    wiringPiI2CWriteReg8(adxl_fd, ADXL_DATA_FORMAT, 0x0B); /* FULL_RES, +-16g */
    wiringPiI2CWriteReg8(adxl_fd, ADXL_BW_RATE, 0x0A);     /* 100Hz 출력 */
    wiringPiI2CWriteReg8(adxl_fd, ADXL_POWER_CTL, 0x08);   /* 측정 시작 */
    delay(20);
    return 0;
}

/* X,Y,Z 6바이트를 한 번에 읽는다(burst read).
 * 한 바이트씩 따로 읽으면 중간에 값이 갱신돼 X와 Y가 서로 다른 시점 값이 될 수 있다. */
static int adxl_read_g(double g[3])
{
    uint8_t reg = ADXL_DATAX0, b[6];
    if (adxl_fd < 0)
        return -1;
    if (write(adxl_fd, &reg, 1) != 1 || read(adxl_fd, b, 6) != 6)
        return -1;
    for (int i = 0; i < 3; i++)
    {
        int16_t raw = (int16_t)(b[2 * i] | (b[2 * i + 1] << 8));
        g[i] = raw * ADXL_LSB_G;
    }
    return 0;
}

/* ============================ 16x2 LCD (PCF8574) ============================ */
/* PCF8574 비트: P0=RS P1=RW P2=EN P3=백라이트 P4~P7=D4~D7 */
#define LCD_RS 0x01
#define LCD_EN 0x04
#define LCD_BL 0x08

static int lcd_fd = -1;
static uint8_t lcd_bl = LCD_BL; /* 백라이트 상태 (LCD 테스트에서 껐다 켬) */

static void lcd_pulse(uint8_t data)
{
    wiringPiI2CWrite(lcd_fd, data | LCD_EN);
    delayMicroseconds(1);
    wiringPiI2CWrite(lcd_fd, data & ~LCD_EN);
    delayMicroseconds(50);
}

static void lcd_write4(uint8_t nibble, uint8_t mode)
{
    uint8_t data = (nibble & 0xF0) | mode | lcd_bl;
    wiringPiI2CWrite(lcd_fd, data);
    lcd_pulse(data);
}

static void lcd_byte(uint8_t val, uint8_t mode)
{
    lcd_write4(val & 0xF0, mode);
    lcd_write4((val << 4) & 0xF0, mode);
}

static void lcd_cmd(uint8_t c)
{
    lcd_byte(c, 0);
    if (c == 0x01 || c == 0x02)
        delay(2); /* clear / home 은 오래 걸림 */
}

static int lcd_init(int addr)
{
    lcd_fd = wiringPiI2CSetup(addr);
    if (lcd_fd >= 0 && wiringPiI2CWrite(lcd_fd, LCD_BL) < 0)
    {
        close(lcd_fd); /* 장치가 응답하지 않음 → LCD 없이 동작 */
        lcd_fd = -1;
    }
    if (lcd_fd < 0)
        return -1;
    delay(50);
    /* 데이터시트의 4비트 모드 초기화 순서 */
    lcd_write4(0x30, 0);
    delay(5);
    lcd_write4(0x30, 0);
    delayMicroseconds(150);
    lcd_write4(0x30, 0);
    lcd_write4(0x20, 0);
    lcd_cmd(0x28); /* 4비트, 2줄, 5x8 */
    lcd_cmd(0x0C); /* 화면 ON, 커서 OFF */
    lcd_cmd(0x06); /* 커서 자동 증가 */
    lcd_cmd(0x01); /* 화면 지우기 */
    return 0;
}

/* line(0/1)에 16칸을 채워서 출력 (남는 칸은 공백 → 이전 글자 잔상 없음) */
static void lcd_line(int line, const char *s)
{
    char buf[17];
    snprintf(buf, sizeof(buf), "%-16s", s);
    lcd_cmd(line ? 0xC0 : 0x80);
    for (int i = 0; i < 16; i++)
        lcd_byte((uint8_t)buf[i], LCD_RS);
}

/* 내용이 바뀐 줄만 다시 쓴다 (I2C 트래픽과 깜빡임 감소) */
static char lcd_cache[2][17];
static void lcd_show(const char *l0, const char *l1)
{
    const char *l[2] = {l0, l1};
    if (lcd_fd < 0) /* LCD 가 없으면 아무것도 안 함 */
        return;
    for (int i = 0; i < 2; i++)
    {
        char buf[17];
        snprintf(buf, sizeof(buf), "%-16s", l[i]);
        if (strcmp(buf, lcd_cache[i]) != 0)
        {
            lcd_line(i, buf);
            strcpy(lcd_cache[i], buf);
        }
    }
}

/* ============================ 기준 좌표계 ============================ */
/*
 * 중력 벡터 g0 를 "수평(위쪽)"으로 삼고 좌표축 e1,e2,e3 를 만든다.
 * 영점 보정은 쓰지 않으므로 main 에서 g0 = (0,0,1), 즉 "센서 z축이 위"로 한 번만 설정한다.
 * → 센서를 평평하게 고정해야 수평이 정확하다.
 *   e3 = g0 방향 (기준 자세에서 위쪽)
 *   e1 = 센서 x축을 e3 에 수직인 평면에 투영한 것  → "기준은 x"
 *   e2 = e3 x e1
 */
static double E1[3], E2[3], E3[3];

static double dot(const double a[3], const double b[3]) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
static double norm(const double a[3]) { return sqrt(dot(a, a)); }

static int build_frame(const double g0[3])
{
    double n = norm(g0);
    if (n < 0.5 || n > 1.5) /* 1g 근처가 아니면 흔들리는 중이었던 것 */
        return -1;
    for (int i = 0; i < 3; i++)
        E3[i] = g0[i] / n;

    double xs[3] = {1, 0, 0};
    double p = dot(xs, E3);
    for (int i = 0; i < 3; i++)
        E1[i] = xs[i] - p * E3[i];
    n = norm(E1);
    if (n < 0.2) /* x축이 거의 수직으로 세워진 경우 */
        return -1;
    for (int i = 0; i < 3; i++)
        E1[i] /= n;

    E2[0] = E3[1] * E1[2] - E3[2] * E1[1];
    E2[1] = E3[2] * E1[0] - E3[0] * E1[2];
    E2[2] = E3[0] * E1[1] - E3[1] * E1[0];
    return 0;
}

/* ============================ 방향 / 밝기 계산 ============================ */
static const char *DIR_NAME[8] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};

/* 두 각도 차이 (0~180) */
static double ang_diff(double a, double b)
{
    double d = fmod(fabs(a - b), 360.0);
    return d > 180.0 ? 360.0 - d : d;
}

/* 필터된 가속도 → 기울기 크기(tilt, 도) 와 방향(heading, 0~360, N=0 시계방향) */
static void compute_tilt(const double g[3], double *tilt, double *heading)
{
    double tx = dot(g, E1), ty = dot(g, E2), tz = dot(g, E3);
    double h = sqrt(tx * tx + ty * ty);
    *tilt = atan2(h, tz) * 180.0 / M_PI;

    /* 가속도센서는 중력의 "반대" 방향(위쪽)을 측정한다.
     * +x 쪽을 아래로 기울이면 x값은 음수가 되므로 부호를 뒤집어야 "내려간 쪽"이 된다.
     * N=+x, E=-y (z가 위일 때 y는 x에서 반시계 90도 = 서쪽) */
    double north = -tx, east = ty;
    if (FLIP_NS)
        north = -north;
    if (FLIP_EW)
        east = -east;
    double hd = atan2(east, north) * 180.0 / M_PI;
    *heading = hd < 0 ? hd + 360.0 : hd;
}

/* 8방향 판정 + 경계 히스테리시스: 현재 구역 중심에서 22.5+HYST 를 넘어야 바뀜 */
static int pick_sector(double heading, int prev)
{
    if (prev >= 0 && ang_diff(heading, prev * 45.0) <= 22.5 + SECTOR_HYST)
        return prev;
    return ((int)floor((heading + 22.5) / 45.0)) % 8;
}

/* 각 LED 밝기: 기울어진 방향과의 각도 차가 0이면 최대, 180(반대)이면 최소.
 * (1+cos)/2 곡선으로 8개가 부드럽게 이어지고, 기울기가 클수록 차이가 커진다. */
static void update_leds(int level, double tilt, double heading)
{
    double k = level ? 0.0 : fmin(tilt / TILT_FULL_DEG, 1.0);
    for (int i = 0; i < 8; i++)
    {
        double w = (1.0 + cos(ang_diff(heading, i * 45.0) * M_PI / 180.0)) / 2.0;
        double b = w * k;           /* 0~1 */
        double lin = pow(b, GAMMA); /* 눈에 보이는 밝기를 선형으로 */
        int duty = PWM_MIN + (int)lround(lin * (PWM_MAX - PWM_MIN));
        softPwmWrite(LED_PINS[i], duty);
    }
}

/* ============================ 버튼 ============================ */
/* 눌린 순간(떨어져 있다가 눌림)을 디바운스해서 한 번만 1 반환 */
static int key_pressed(void)
{
    static int stable = HIGH, last = HIGH;
    static unsigned int changed_at = 0;
    int now = digitalRead(KEY_PIN);
    if (now != last)
    {
        last = now;
        changed_at = millis();
    }
    if (millis() - changed_at > 30 && now != stable)
    {
        stable = now;
        if (stable == LOW)
            return 1;
    }
    return 0;
}

/* ============================ 공통 유틸 ============================ */
static volatile sig_atomic_t running = 1;
static void on_signal(int sig)
{
    (void)sig;
    running = 0;
}

static void leds_all(int duty)
{
    for (int i = 0; i < 8; i++)
        softPwmWrite(LED_PINS[i], duty);
}

static void lcd_clear(void)
{
    if (lcd_fd < 0)
        return;
    lcd_cmd(0x01);
    memset(lcd_cache, 0, sizeof(lcd_cache)); /* 캐시도 비워야 다음 lcd_show 가 다시 씀 */
}

/* Enter 가 입력됐는지 "기다리지 않고" 확인 (select 의 timeout 0) */
static int enter_pressed(void)
{
    fd_set set;
    struct timeval tv = {0, 0};
    FD_ZERO(&set);
    FD_SET(STDIN_FILENO, &set);
    if (select(STDIN_FILENO + 1, &set, NULL, NULL, &tv) <= 0)
        return 0;
    int c;
    while ((c = getchar()) != '\n' && c != EOF) /* 입력된 줄을 비운다 */
        ;
    return 1;
}

/* ms 동안 기다리되, Enter 나 Ctrl+C 가 오면 1 을 반환해 즉시 빠져나간다 */
static int wait_ms(int ms)
{
    for (int t = 0; t < ms; t += 10)
    {
        if (!running || enter_pressed())
            return 1;
        delay(10);
    }
    return 0;
}

static void cleanup(void)
{
    leds_all(0);
    delay(50);
    for (int i = 0; i < 8; i++)
    {
        softPwmStop(LED_PINS[i]);
        pinMode(LED_PINS[i], OUTPUT);
        digitalWrite(LED_PINS[i], LOW);
    }
    if (lcd_fd >= 0)
    {
        lcd_cmd(0x01);
        wiringPiI2CWrite(lcd_fd, 0); /* 백라이트 끔 */
    }
}

/* ============================ 1. LED 테스트 ============================ */
static void test_led(void)
{
    printf("\n[LED TEST]\n");
    printf("  1) N -> NE -> ... -> NW 순서로 하나씩 켬 : 원형 배치에서 시계방향으로 도는지 확인\n");
    printf("  2) 8개 전체를 PWM 으로 서서히 밝게/어둡게 : 밝기가 부드럽게 변하는지 확인\n");
    printf("  Enter: 메뉴로\n");
    lcd_clear();

    for (;;)
    {
        for (int i = 0; i < 8; i++)
        {
            char l1[17];
            snprintf(l1, sizeof(l1), "%-2s  GPIO%d", DIR_NAME[i], LED_PINS[i]);
            lcd_show("LED TEST", l1);
            printf("  %-2s : GPIO%-2d ON\n", DIR_NAME[i], LED_PINS[i]);
            fflush(stdout);
            leds_all(0);
            softPwmWrite(LED_PINS[i], PWM_MAX);
            if (wait_ms(400))
                goto done;
        }
        leds_all(0);
        lcd_show("LED TEST", "PWM fade");
        printf("  PWM fade 0 -> 100 -> 0\n");
        for (int d = 0; d <= 200; d += 2)
        {
            double b = (d <= 100 ? d : 200 - d) / 100.0;
            leds_all((int)lround(pow(b, GAMMA) * PWM_RANGE)); /* 감마 보정해서 눈에 고르게 */
            if (wait_ms(20))
                goto done;
        }
    }
done:
    leds_all(0);
}

/* ============================ 2. KEY 테스트 ============================ */
static void test_key(void)
{
    printf("\n[KEY TEST] GPIO%d\n", KEY_PIN);
    printf("  - 안 누르면 1(HIGH), 누르면 0(LOW) 이어야 한다. 누르는 동안 LED 전체가 켜짐\n");
    printf("  - 한 번 눌렀는데 여러 번 세지면 접촉 불량, 계속 0 이면 GND 쪽 배선 확인\n");
    printf("  현재 상태: %d\n", digitalRead(KEY_PIN));
    printf("  Enter: 메뉴로\n");
    lcd_clear();

    int count = 0, last_raw = -1;
    while (!wait_ms(10))
    {
        int raw = digitalRead(KEY_PIN);
        if (raw != last_raw)
        {
            leds_all(raw == LOW ? PWM_MAX : 0);
            last_raw = raw;
        }
        if (key_pressed())
        {
            count++;
            printf("  pressed! count=%d\n", count);
            fflush(stdout);
        }
        char l1[17];
        snprintf(l1, sizeof(l1), "%-8s cnt:%d", raw == LOW ? "PRESSED" : "RELEASED", count % 1000);
        lcd_show("KEY TEST", l1);
    }
    leds_all(0);
}

/* ============================ 3. LCD 테스트 ============================ */
static void test_lcd(int *addr)
{
    printf("\n[LCD TEST]\n");
    if (lcd_fd < 0)
    { /* 처음에 못 찾았으면 흔한 주소 두 개를 다시 시도 */
        const int cand[2] = {0x27, 0x3F};
        for (int k = 0; k < 2 && lcd_fd < 0; k++)
            if (lcd_init(cand[k]) == 0)
                *addr = cand[k];
    }
    if (lcd_fd < 0)
    {
        printf("  LCD 응답 없음 (0x27, 0x3F 모두 실패)\n");
        printf("  -> SDA(3번 핀)/SCL(5번 핀)/5V/GND 배선 확인, 'i2cdetect -y 1' 로 주소 확인\n");
        return;
    }
    printf("  LCD 주소 0x%02X 응답 OK\n", *addr);
    printf("  1) 글자 출력\n");
    printf("  2) 32칸 전부 채움 : 칸이 안 보이면 LCD 뒷면 파란 가변저항(명암)을 드라이버로 돌림\n");
    printf("  3) 백라이트 깜빡임\n");
    printf("  4) 숫자 카운트 (화면 갱신 확인)\n");
    printf("  Enter: 메뉴로\n");

    char full[17];
    memset(full, 0xFF, 16); /* 0xFF = 모든 점이 켜진 문자 */
    full[16] = '\0';

    for (;;)
    {
        char l1[17];
        lcd_clear();
        snprintf(l1, sizeof(l1), "I2C addr: 0x%02X", *addr);
        lcd_show("LCD TEST OK", l1);
        if (wait_ms(1500))
            break;

        lcd_show(full, full);
        if (wait_ms(1500))
            break;

        lcd_show("Backlight", "blink x3");
        int stop = 0;
        for (int i = 0; i < 6 && !stop; i++)
        {
            lcd_bl = (i % 2 == 0) ? 0 : LCD_BL;
            wiringPiI2CWrite(lcd_fd, lcd_bl);
            stop = wait_ms(300);
        }
        lcd_bl = LCD_BL;
        wiringPiI2CWrite(lcd_fd, lcd_bl);
        if (stop)
            break;

        for (int n = 0; n <= 20; n++)
        {
            snprintf(l1, sizeof(l1), "%d", n);
            lcd_show("Counter", l1);
            if (wait_ms(100))
            {
                stop = 1;
                break;
            }
        }
        if (stop)
            break;
    }
    lcd_bl = LCD_BL;
    wiringPiI2CWrite(lcd_fd, lcd_bl);
    lcd_clear();
}

/* ============================ 4. 가속도센서 테스트 ============================ */
static void test_adxl(void)
{
    printf("\n[ADXL345 TEST]\n");
    if (adxl_fd < 0 && adxl_init() < 0)
    {
        printf("  응답 없음 -> CS->3.3V, SDO->GND, SDA(3번)/SCL(5번), VCC 3.3V 확인\n");
        printf("              'i2cdetect -y 1' 에 53 이 보여야 함\n");
        return;
    }
    printf("  DEVID = 0xE5 OK (I2C 0x53)\n");
    printf("  확인 포인트\n");
    printf("   - 평평하게 두면 X=0.00, Y=0.00, Z=+1.00 근처, |g| = 1.00 근처\n");
    printf("   - 센서의 +X 화살표 쪽을 아래로 기울이면 X 가 음수, dir=N  (반대면 FLIP_NS=1)\n");
    printf("   - +X 기준 오른쪽(시계방향 90도)을 아래로 기울이면 dir=E    (반대면 FLIP_EW=1)\n");
    printf("   - 가만히 두었을 때 noise 가 0.02g 이하면 정상 (크면 배선 접촉/전원 확인)\n");
    printf("  Enter: 메뉴로\n\n");
    lcd_clear();

    double f[3];
    if (adxl_read_g(f) < 0)
    {
        printf("  읽기 실패\n");
        return;
    }
    double sum[3] = {0}, sq[3] = {0}, noise = 0;
    int n = 0, errors = 0;
    unsigned int last_print = 0;

    while (!wait_ms(LOOP_MS))
    {
        double g[3];
        if (adxl_read_g(g) < 0)
        {
            errors++;
            continue;
        }
        for (int i = 0; i < 3; i++)
        {
            f[i] += EMA_ALPHA * (g[i] - f[i]);
            sum[i] += g[i];
            sq[i] += g[i] * g[i];
        }
        if (++n == 50)
        { /* 1초(50샘플)마다 축별 표준편차의 최댓값 = 노이즈 */
            noise = 0;
            for (int i = 0; i < 3; i++)
            {
                double m = sum[i] / n;
                noise = fmax(noise, sqrt(fmax(sq[i] / n - m * m, 0)));
                sum[i] = sq[i] = 0;
            }
            n = 0;
        }

        double tilt, heading;
        compute_tilt(f, &tilt, &heading);
        const char *dir = tilt < LEVEL_ENTER ? "LEVEL" : DIR_NAME[pick_sector(heading, -1)];

        if (millis() - last_print > 200)
        {
            last_print = millis();
            printf("\r  X=%+.2f Y=%+.2f Z=%+.2f |g|=%.2f  tilt=%4.1f dir=%-5s noise=%.3fg err=%d   ",
                   f[0], f[1], f[2], norm(f), tilt, dir, noise, errors);
            fflush(stdout);

            char l0[17], l1[17];
            snprintf(l0, sizeof(l0), "X%+.2f Y%+.2f", f[0], f[1]);
            snprintf(l1, sizeof(l1), "Z%+.2f %-5s%2.0f%c", f[2], tilt < LEVEL_ENTER ? "--" : dir, tilt, 0xDF);
            lcd_show(l0, l1);
        }
    }
    printf("\n");
}

/* ============================ 5. 본 프로그램 ============================ */
static void run_tilt(void)
{
    if (adxl_fd < 0 && adxl_init() < 0)
    {
        printf("\n  가속도센서가 없어서 실행할 수 없음. 4번 테스트로 먼저 확인하세요.\n");
        return;
    }
    printf("\n[RUN] 기울기 방향 표시. KEY: LED 켜기/끄기, Enter: 메뉴로\n");

    /* 시작 시 LED 순서대로 한 바퀴 (배선 확인용) */
    for (int i = 0; i < 8; i++)
    {
        softPwmWrite(LED_PINS[i], PWM_MAX);
        delay(80);
        softPwmWrite(LED_PINS[i], 0);
    }

    double f[3]; /* 필터된 가속도 */
    adxl_read_g(f);
    int level = 1, sector = -1;
    int led_on = 1; /* KEY 로 토글: 1 = LED 표시, 0 = LED 전부 끔 */
    unsigned int last_print = 0;

    while (!wait_ms(LOOP_MS))
    {
        if (key_pressed())
        {
            led_on = !led_on;
            printf("[KEY] LED %s\n", led_on ? "ON" : "OFF");
            if (!led_on)
                leds_all(0);
        }

        double g[3];
        if (adxl_read_g(g) < 0)
        {
            lcd_show("I2C read error", "");
            delay(100);
            continue;
        }
        for (int i = 0; i < 3; i++)
            f[i] += EMA_ALPHA * (g[i] - f[i]);

        double tilt, heading;
        compute_tilt(f, &tilt, &heading);

        /* 수평 판정 (히스테리시스) */
        if (level && tilt > LEVEL_EXIT)
            level = 0;
        else if (!level && tilt < LEVEL_ENTER)
            level = 1;

        char l0[17], l1[17];
        if (level)
        {
            sector = -1;
            snprintf(l0, sizeof(l0), "DIR: LEVEL");
        }
        else
        {
            sector = pick_sector(heading, sector);
            snprintf(l0, sizeof(l0), "DIR: %-2s  %3.0f%c", DIR_NAME[sector], heading, 0xDF);
        }
        snprintf(l1, sizeof(l1), "Tilt: %4.1f%c", tilt, 0xDF); /* 0xDF = LCD의 도(°) 기호 */
        lcd_show(l0, l1);
        if (led_on)
            update_leds(level, tilt, heading);

        if (millis() - last_print > 200)
        { /* 터미널 디버그 출력 (5Hz) */
            last_print = millis();
            printf("g=(%+.2f %+.2f %+.2f) tilt=%5.1f head=%5.1f dir=%s\n",
                   f[0], f[1], f[2], tilt, heading, level ? "LEVEL" : DIR_NAME[sector]);
            fflush(stdout);
        }
    }
    leds_all(0);
}

/* ============================ main (메뉴) ============================ */
int main(int argc, char *argv[])
{
    int lcd_addr = argc > 1 ? (int)strtol(argv[1], NULL, 0) : 0x27;

    if (wiringPiSetupGpio() < 0)
    { /* BCM 번호 사용 */
        fprintf(stderr, "wiringPiSetupGpio failed\n");
        return 1;
    }
    /* SA_RESTART 를 빼서, 메뉴 입력 대기(fgets) 중에도 Ctrl+C 로 바로 빠져나오게 한다 */
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_signal;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    pinMode(KEY_PIN, INPUT);
    pullUpDnControl(KEY_PIN, PUD_UP);
    for (int i = 0; i < 8; i++)
        softPwmCreate(LED_PINS[i], 0, PWM_RANGE);

    const double up[3] = {0, 0, 1};
    build_frame(up); /* 기준: 센서 z축이 위 (영점 보정 없음) */

    if (lcd_init(lcd_addr) < 0)
        printf("LCD not found at 0x%02X (3번 테스트에서 0x27/0x3F 재시도)\n", lcd_addr);
    if (adxl_init() < 0)
        printf("ADXL345 not found (4번 테스트에서 확인)\n");

    char buf[32];
    while (running)
    {
        lcd_clear();
        lcd_show("1LED 2KEY 3LCD", "4ACC 5RUN 0EXIT");
        printf("\n========== MENU ==========\n");
        printf(" 1. LED 테스트\n");
        printf(" 2. KEY 테스트\n");
        printf(" 3. LCD 테스트\n");
        printf(" 4. 가속도센서(ADXL345) 테스트\n");
        printf(" 5. 기울기 방향 표시 실행\n");
        printf(" 0. 종료\n");
        printf("선택> ");
        fflush(stdout);

        if (fgets(buf, sizeof(buf), stdin) == NULL) /* Ctrl+C 또는 입력 끝 */
            break;
        if (buf[0] == '\n') /* 그냥 Enter 는 무시 (atoi("") 가 0 이라 종료되는 것 방지) */
            continue;
        switch (atoi(buf))
        {
        case 1:
            test_led();
            break;
        case 2:
            test_key();
            break;
        case 3:
            test_lcd(&lcd_addr);
            break;
        case 4:
            test_adxl();
            break;
        case 5:
            run_tilt();
            break;
        case 0:
            running = 0;
            break;
        default:
            printf("0~5 중에서 고르세요\n");
            break;
        }
    }

    cleanup();
    printf("\nbye\n");
    return 0;
}
