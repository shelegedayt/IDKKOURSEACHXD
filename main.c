#define F_CPU 8000000UL
#include <avr/io.h>
#include <util/delay.h>
#include <avr/pgmspace.h>
#include <avr/eeprom.h>
#include <stdio.h>
#include <string.h>

// ================= LCD (Nokia 5110) - Port D =================
#define LCD_SCE  PD2
#define LCD_RST  PD3
#define LCD_DC   PD4
#define LCD_DIN  PD5
#define LCD_SCLK PD6

// ================= KEYPAD - Port B =================
#define KEY_ROW0 PB0
#define KEY_ROW1 PB1
#define KEY_ROW2 PB2
#define KEY_ROW3 PB3
#define KEY_COL0 PB4
#define KEY_COL1 PB5
#define KEY_COL2 PB6

// Управляющие пины (подключи в Proteus к PC1-PC4)
#define MUX_A1  PC0
#define MUX_B1  PC1
#define MUX_C1  PC2
#define MUX_D1  PC3

#define MUX_A2  PC4   // A2
#define MUX_B2  PC5   // B2
#define MUX_C2  PD0   // C2
#define MUX_D2  PD1   // D2
// Выход сигнала (подключи в Proteus к PC0)
#define MUX_OUT1 PD7
#define MUX_OUT2 PB7
//
#define MUX_PORT    PORTC
#define MUX_DDR     DDRC
#define MUX_PIN     PINC

// Порты для второго мультиплексора
#define MUX2_PORT_CTRL PORTC  // Для A, B (PC4, PC5)
#define MUX2_PORT_CTRL2 PORTD // Для C, D (PD0, PD1)
#define MUX2_DDR_CTRL DDRC
#define MUX2_DDR_CTRL2 DDRD
#define MUX2_PIN PINB  // Читаем с PB7

// ================= КАНАЛЫ КНОПОК =================
#define CH_DOOR     0   // X0 - кнопка двери
#define CH_ENTREE_1 1   // X1 - Entree датчик 1
#define CH_ENTREE_2 2   // X2 - Entree датчик 2
#define CH_ENTREE_3 3   // X3 - Entree датчик 3
#define CH_ENTREE_4 4   // X4 - Entree датчик 4
#define CH_BIGROOM_1 5   // X5 - Entree датчик 5
#define CH_BIGROOM_2 6   // X6 - Entree датчик 6
#define CH_BIGROOM_3 7   // X7 - Entree датчик 7
#define CH_SMALLROOM_1 8   // X8 - Entree датчик 8
#define CH_SMALLROOM_2 9   // X9 - Entree датчик 9
#define CH_SMALLROOM_3 10   // X10 - Entree датчик 10
#define CH_WC_1 11   // X11 - Entree датчик 11
#define CH_WC_2	12   // X12 - Entree датчик 12
#define CH_KITCHEN_1 13   // X13 - Entree датчик 13
#define CH_KITCHEN_2 14   // X14 - Entree датчик 14
#define CH_KITCHEN_3 15   // X15 - Entree датчик 15
#define CH_HALL_1 0   // X1 - Entree датчик 1
#define CH_HALL_2 1   // X2 - Entree датчик 2
#define CH_HALL_3 2   // X3 - Entree датчик 3
#define CH_CORRIDOR_1 3   // X4 - Entree датчик 2
#define CH_CORRIDOR_2 4   // X5 - Entree датчик 3

uint8_t prev_screen = 10;
uint8_t alarm_screen_active = 0;
uint16_t alarm_timer = 0;      // ? Было uint8_t, стало uint16_t!
uint8_t prev_alert_state = 0;
#define ALARM_ITERATIONS 500   // ? Поставьте нужное время здесь

uint8_t status_msg_active = 0;
uint16_t status_msg_timer = 0;
#define STATUS_MSG_ITERATIONS 150  // ~1.5 секунды (150 ? 10мс)
#define SCREEN_STATUS_MSG 21       // ID экрана сообщения

// Глобальные переменные состояний
volatile uint8_t btn_door = 0;
volatile uint8_t btn_entree_1 = 0;
volatile uint8_t btn_entree_2 = 0;
volatile uint8_t btn_entree_3 = 0;
volatile uint8_t btn_entree_4 = 0;
volatile uint8_t btn_bigroom_1 = 0;
volatile uint8_t btn_bigroom_2 = 0;
volatile uint8_t btn_bigroom_3 = 0;
volatile uint8_t btn_smallroom_1 = 0;
volatile uint8_t btn_smallroom_2 = 0;
volatile uint8_t btn_smallroom_3 = 0;
volatile uint8_t btn_wc_1 = 0;
volatile uint8_t btn_wc_2 = 0;
volatile uint8_t btn_kitchen_1 = 0;
volatile uint8_t btn_kitchen_2 = 0;
volatile uint8_t btn_kitchen_3 = 0;
volatile uint8_t btn_hall_1 = 0;
volatile uint8_t btn_hall_2 = 0;
volatile uint8_t btn_hall_3 = 0;
volatile uint8_t btn_corridor_1 = 0;
volatile uint8_t btn_corridor_2 = 0;

// ================= Раскладка клавиатуры =================
const char keys[4][3] = {
	{'*', '0', '#'},  // Row 3 (физически нижняя)
	{'7', '8', '9'},   // Row 2
	{'4', '5', '6'},   // Row 1
	{'1', '2', '3'}    // Row 0 (физически верхняя)
};

// ================= ПАРОЛЬ И СОСТОЯНИЯ =================
const char CORRECT_PASS[] = "6767";
uint8_t system_armed = 1;

// Структура одной записи в журнале
typedef struct {
	uint8_t zone_id;       // Номер зоны (0-15)
	uint8_t event_count;   // Счетчик срабатываний
} LogEntry;

// Выделяем место в памяти EEPROM для 5 последних событий
// EEMEM означает, что переменная лежит в энергонезависимой памяти
LogEntry event_log[5] EEMEM;

// Переменная для хранения индекса текущей записи в EEPROM (в ОЗУ)
uint8_t log_index = 0;

// ================= ШРИФТ 5x7 =================
const uint8_t font5x7[][5] PROGMEM = {
	{0x00, 0x00, 0x00, 0x00, 0x00}, {0x00, 0x00, 0x5F, 0x00, 0x00},
	{0x00, 0x07, 0x00, 0x07, 0x00}, {0x14, 0x7F, 0x14, 0x7F, 0x14},
	{0x24, 0x2A, 0x7F, 0x2A, 0x12}, {0x23, 0x13, 0x08, 0x64, 0x62},
	{0x36, 0x49, 0x55, 0x22, 0x50}, {0x00, 0x05, 0x03, 0x00, 0x00},
	{0x00, 0x1C, 0x22, 0x41, 0x00}, {0x00, 0x41, 0x22, 0x1C, 0x00},
	{0x14, 0x08, 0x3E, 0x08, 0x14}, {0x08, 0x08, 0x3E, 0x08, 0x08},
	{0x00, 0x50, 0x30, 0x00, 0x00}, {0x08, 0x08, 0x08, 0x08, 0x08},
	{0x00, 0x60, 0x60, 0x00, 0x00}, {0x20, 0x10, 0x08, 0x04, 0x02},
	{0x3E, 0x51, 0x49, 0x45, 0x3E}, {0x00, 0x42, 0x7F, 0x40, 0x00},
	{0x42, 0x61, 0x51, 0x49, 0x46}, {0x21, 0x41, 0x45, 0x4B, 0x31},
	{0x18, 0x14, 0x12, 0x7F, 0x10}, {0x27, 0x45, 0x45, 0x45, 0x39},
	{0x3C, 0x4A, 0x49, 0x49, 0x30}, {0x01, 0x71, 0x09, 0x05, 0x03},
	{0x36, 0x49, 0x49, 0x49, 0x36}, {0x06, 0x49, 0x49, 0x29, 0x1E},
	{0x00, 0x36, 0x36, 0x00, 0x00}, {0x00, 0x56, 0x36, 0x00, 0x00},
	{0x08, 0x14, 0x22, 0x41, 0x00}, {0x14, 0x14, 0x14, 0x14, 0x14},
	{0x00, 0x41, 0x22, 0x14, 0x08}, {0x02, 0x01, 0x51, 0x09, 0x06},
	{0x32, 0x49, 0x79, 0x41, 0x3E}, {0x7E, 0x11, 0x11, 0x11, 0x7E},
	{0x7F, 0x49, 0x49, 0x49, 0x36}, {0x3E, 0x41, 0x41, 0x41, 0x22},
	{0x7F, 0x41, 0x41, 0x22, 0x1C}, {0x7F, 0x49, 0x49, 0x49, 0x41},
	{0x7F, 0x09, 0x09, 0x09, 0x01}, {0x3E, 0x41, 0x49, 0x49, 0x7A},
	{0x7F, 0x08, 0x08, 0x08, 0x7F}, {0x00, 0x41, 0x7F, 0x41, 0x00},
	{0x20, 0x40, 0x41, 0x3F, 0x01}, {0x7F, 0x08, 0x14, 0x22, 0x41},
	{0x7F, 0x40, 0x40, 0x40, 0x40}, {0x7F, 0x02, 0x0C, 0x02, 0x7F},
	{0x7F, 0x04, 0x08, 0x10, 0x7F}, {0x3E, 0x41, 0x41, 0x41, 0x3E},
	{0x7F, 0x09, 0x09, 0x09, 0x06}, {0x3E, 0x41, 0x51, 0x21, 0x5E},
	{0x7F, 0x09, 0x19, 0x29, 0x46}, {0x46, 0x49, 0x49, 0x49, 0x31},
	{0x01, 0x01, 0x7F, 0x01, 0x01}, {0x3F, 0x40, 0x40, 0x40, 0x3F},
	{0x1F, 0x20, 0x40, 0x20, 0x1F}, {0x3F, 0x40, 0x38, 0x40, 0x3F},
	{0x63, 0x14, 0x08, 0x14, 0x63}, {0x07, 0x08, 0x70, 0x08, 0x07},
	{0x61, 0x51, 0x49, 0x45, 0x43}
};

void lcd_write(uint8_t data, uint8_t cmd) {
	if (cmd)
	PORTD |= (1 << LCD_DC);
	else
	PORTD &= ~(1 << LCD_DC);
	
	_delay_us(1); // Важная задержка!
	
	PORTD &= ~(1 << LCD_SCE);
	_delay_us(1);
	
	for (uint8_t i = 0; i < 8; i++) {
		if (data & 0x80)
		PORTD |= (1 << LCD_DIN);
		else
		PORTD &= ~(1 << LCD_DIN);
		
		PORTD |= (1 << LCD_SCLK);
		_delay_us(1); // Задержка между тактами
		PORTD &= ~(1 << LCD_SCLK);
		_delay_us(1);
		
		data <<= 1;
	}
	
	PORTD |= (1 << LCD_SCE);
	_delay_us(1);
}

void lcd_init() {
	DDRD |= (1<<LCD_SCE)|(1<<LCD_RST)|(1<<LCD_DC)|(1<<LCD_DIN)|(1<<LCD_SCLK);
	
	// Сброс
	PORTD &= ~(1 << LCD_RST);
	_delay_ms(100); // Увеличь задержку!
	PORTD |= (1 << LCD_RST);
	_delay_ms(100);
	
	// Команды инициализации
	lcd_write(0x21, 0);  // Расширенный набор команд
	lcd_write(0xB8, 0);  // Контрастность (было 0xBF - уменьши!)
	lcd_write(0x04, 0);  // Температурный коэффициент
	lcd_write(0x14, 0);  // Bias system
	_delay_ms(10);
	lcd_write(0x20, 0);  // Базовый набор команд
	lcd_write(0x0C, 0);  // Нормальный режим
	lcd_write(0x80, 0);  // X = 0
	lcd_write(0x40, 0);  // Y = 0
}

void lcd_clear() {
	lcd_write(0x80, 0);  // X = 0
	lcd_write(0x40, 0);  // Y = 0
	for (uint16_t i = 0; i < 504; i++) {
		lcd_write(0x00, 1);
	}
	lcd_write(0x80, 0);
	lcd_write(0x40, 0);
}

void lcd_set_addr(uint8_t x, uint8_t y) {
	lcd_write(0x80 | (x & 0x7F), 0);  // Маска 0x7F для безопасности
	lcd_write(0x40 | (y & 0x07), 0);  // Маска 0x07 для Y (0-7)
}

void lcd_char(char c) {
	if (c < 0x20 || c > 0x7E) c = 0x20;
	uint8_t idx = c - 0x20;
	for (uint8_t i = 0; i < 5; i++)
	lcd_write(pgm_read_byte(&font5x7[idx][i]), 1);
	lcd_write(0x00, 1);
}

void lcd_print_at(const char *str, uint8_t x, uint8_t y) {
	lcd_set_addr(x, y);
	while (*str) lcd_char(*str++);
}

void lcd_print(const char *str) {
	while (*str) lcd_char(*str++);
}

void keypad_init() {
	DDRB |= (1<<KEY_ROW0)|(1<<KEY_ROW1)|(1<<KEY_ROW2)|(1<<KEY_ROW3);
	DDRB &= ~((1<<KEY_COL0)|(1<<KEY_COL1)|(1<<KEY_COL2));
	PORTB |= (1<<KEY_COL0)|(1<<KEY_COL1)|(1<<KEY_COL2);
	PORTB |= 0x0F;
}

char keypad_scan() {
	for (uint8_t r = 0; r < 4; r++) {
		PORTB |= 0x0F;
		PORTB &= ~(1 << (KEY_ROW0 + r));
		_delay_us(10);
		if (!(PINB & (1 << KEY_COL0))) { PORTB |= 0x0F; return keys[r][0]; }
		if (!(PINB & (1 << KEY_COL1))) { PORTB |= 0x0F; return keys[r][1]; }
		if (!(PINB & (1 << KEY_COL2))) { PORTB |= 0x0F; return keys[r][2]; }
	}
	PORTB |= 0x0F;
	return 0;
}

char keypad_get_key() {
	char k = keypad_scan();
	if (k) {
		_delay_ms(40);
		while (keypad_scan() == k);
		return k;
	}
	return 0;
}

// Замените эти две функции в коде
uint8_t check_mux1_button(uint8_t channel) {
	PORTC &= ~((1 << MUX_A1) | (1 << MUX_B1) | (1 << MUX_C1) | (1 << MUX_D1));
	if (channel & 1) PORTC |= (1 << MUX_A1);
	if (channel & 2) PORTC |= (1 << MUX_B1);
	if (channel & 4) PORTC |= (1 << MUX_C1);
	if (channel & 8) PORTC |= (1 << MUX_D1);
	_delay_us(20); // Только на переключение мультиплексора
	return (PIND & (1 << MUX_OUT1)) ? 1 : 0; // Читаем напрямую
}

uint8_t check_mux2_button(uint8_t channel) {
	PORTC &= ~((1 << MUX_A2) | (1 << MUX_B2));
	PORTD &= ~((1 << MUX_C2) | (1 << MUX_D2));
	if (channel & 1) PORTC |= (1 << MUX_A2); else PORTC &= ~(1 << MUX_A2);
	if (channel & 2) PORTC |= (1 << MUX_B2); else PORTC &= ~(1 << MUX_B2);
	if (channel & 4) PORTD |= (1 << MUX_C2); else PORTD &= ~(1 << MUX_C2);
	if (channel & 8) PORTD |= (1 << MUX_D2); else PORTD &= ~(1 << MUX_D2);
	_delay_us(20);
	return (PINB & (1 << MUX_OUT2)) ? 1 : 0; // Читаем напрямую
}

void scan_all_buttons() {
	btn_door = check_mux1_button(CH_DOOR);
	btn_entree_1 = check_mux1_button(CH_ENTREE_1);
	btn_entree_2 = check_mux1_button(CH_ENTREE_2);
	btn_entree_3 = check_mux1_button(CH_ENTREE_3);
	btn_entree_4 = check_mux1_button(CH_ENTREE_4);
	btn_bigroom_1 = check_mux1_button(CH_BIGROOM_1);
	btn_bigroom_2 = check_mux1_button(CH_BIGROOM_2);
	btn_bigroom_3 = check_mux1_button(CH_BIGROOM_3);
	btn_smallroom_1 = check_mux1_button(CH_SMALLROOM_1);
	btn_smallroom_2 = check_mux1_button(CH_SMALLROOM_2);
	btn_smallroom_3 = check_mux1_button(CH_SMALLROOM_3);
	btn_wc_1 = check_mux1_button(CH_WC_1);
	btn_wc_2 = check_mux1_button(CH_WC_2);
	btn_kitchen_1 = check_mux1_button(CH_KITCHEN_1);
	btn_kitchen_2 = check_mux1_button(CH_KITCHEN_2);
	btn_kitchen_3 = check_mux1_button(CH_KITCHEN_3);
	btn_hall_1 = check_mux2_button(CH_HALL_1);
	btn_hall_2 = check_mux2_button(CH_HALL_2);
	btn_hall_3 = check_mux2_button(CH_HALL_3);
	btn_corridor_1 = check_mux2_button(CH_CORRIDOR_1);
	btn_corridor_2 = check_mux2_button(CH_CORRIDOR_2);
}
// ================= КНОПКА ДВЕРИ =================
void door_btn_init() {
	// Инициализация управляющих пинов мультиплексора (PC1-PC4) как ВЫХОДЫ
	DDRC |= (1<<MUX_A1) | (1<<MUX_B1) | (1<<MUX_C1) | (1<<MUX_D1);
	
	// Устанавливаем адрес 0000 для выбора канала X0
	PORTC &= ~((1<<MUX_A1) | (1<<MUX_B1) | (1<<MUX_C1) | (1<<MUX_D1));
	
	// Выход мультиплексора (PD7) как ВХОД
	DDRD &= ~(1 << MUX_OUT1);
	
}

uint8_t door_check_status() {
	// 1. Выбираем канал X0 (адрес 0000)
	PORTC &= ~((1 << MUX_A1) | (1 << MUX_B1) | (1 << MUX_C1) | (1 << MUX_D1));
	
	_delay_us(10); // Ждем переключения мультиплексора

	// 2. Читаем пин PD7 (MUX_OUT), а не PINC!
	if ((PIND & (1 << MUX_OUT1)) != 0) {
		_delay_ms(20); // Антидребезг
		
		if ((PIND & (1 << MUX_OUT1)) != 0) {
			return 1; // Кнопка нажата (HIGH)
		}
	}
	return 0; // Кнопка не нажата
}
// ================= CD4067 ФУНКЦИИ (НОВЫЕ) =================

void mux_init1() {
	// 1. Управляющие пины (PC1-PC4) как ВЫХОДЫ
	DDRC |= (1<<MUX_A1) | (1<<MUX_B1) | (1<<MUX_C1) | (1<<MUX_D1);
	
	// 2. Сигнальный пин (PC0) как ВХОД (для АЦП)
	DDRD &= ~(1<<MUX_OUT1);
	PORTD &= ~(1<<MUX_OUT1); // Без подтяжки
	
	// 3. Инициализация АЦП (один раз)
	ADMUX = (1 << REFS0);  // Опорное напряжение: AVCC
	ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0); // Вкл, делитель 128
}

void mux_init2() {
	// Управляющие пины как ВЫХОДЫ
	MUX2_DDR_CTRL |= (1 << MUX_A2) | (1 << MUX_B2);  // PC4, PC5
	MUX2_DDR_CTRL2 |= (1 << MUX_C2) | (1 << MUX_D2); // PD0, PD1
	
	// Устанавливаем начальный адрес 0000
	PORTC &= ~((1 << MUX_A2) | (1 << MUX_B2));
	PORTD &= ~((1 << MUX_C2) | (1 << MUX_D2));
	
	// Выход мультиплексора (PB7) как ВХОД
	DDRB &= ~(1 << MUX_OUT2);
	
}

// Выбор канала мультиплексора (0-15)
void mux_select1(uint8_t ch) {
	// Устанавливаем биты на пинах A, B, C, D в соответствии с номером канала
	if (ch & 1) PORTC |= (1<<MUX_A1); else PORTC &= ~(1<<MUX_A1);
	if (ch & 2) PORTC |= (1<<MUX_B1); else PORTC &= ~(1<<MUX_B1);
	if (ch & 4) PORTC |= (1<<MUX_C1); else PORTC &= ~(1<<MUX_C1);
	if (ch & 8) PORTC |= (1<<MUX_D1); else PORTC &= ~(1<<MUX_D1);
	_delay_us(20); // Ждём стабилизации сигнала
}

void mux_select2(uint8_t channel) {
	// Устанавливаем биты на пинах A, B, C, D
	if (channel & 1) PORTC |= (1 << MUX_A2); else PORTC &= ~(1 << MUX_A2);
	if (channel & 2) PORTC |= (1 << MUX_B2); else PORTC &= ~(1 << MUX_B2);
	if (channel & 4) PORTD |= (1 << MUX_C2); else PORTD &= ~(1 << MUX_C2);
	if (channel & 8) PORTD |= (1 << MUX_D2); else PORTD &= ~(1 << MUX_D2);
	
	_delay_us(20); // Ждем стабилизации
}

// ================= ЭКРАНЫ =================

void show_auth_screen() {
	lcd_clear();
	lcd_print_at("SECURITY SYS", 0, 0);
	lcd_print_at("STATUS:", 0, 2);
	lcd_print_at("DISARMED", 0, 3);
	lcd_print_at("ENTER PIN:", 0, 4);
}

void show_door_screen() {
	lcd_clear();
	lcd_print_at("DOOR STATUS", 15, 0);
	lcd_print_at("------------", 12, 1);
	
	if (door_check_status()) {
		lcd_print_at("OPEN", 22, 3);
		lcd_print_at("ALERT", 16, 4); 
		} else {
		lcd_print_at("CLOSED", 18, 3);
		lcd_print_at("SECURED", 24, 4);     
	}
	lcd_print_at("*:EXIT", 20, 5);
}

void show_Entree_screen() {
	scan_all_buttons();
	lcd_clear();
	_delay_ms(10);
	
	lcd_print_at("ENTREE", 28, 0);
	lcd_print_at("==============", 0, 1);
	
	lcd_print_at("IR:", 0, 2);
	if (btn_entree_1) lcd_print_at("AL", 18, 2);
	else lcd_print_at("OK", 18, 2);
	
	lcd_print_at("VBR:", 0, 3);
	if (btn_entree_2) lcd_print_at("AL", 24, 3);
	else lcd_print_at("OK", 24, 3);
	
	lcd_print_at("CMB:", 0, 4);
	if (btn_entree_3) lcd_print_at("AL", 24, 4);
	else lcd_print_at("OK", 24, 4);
	
	lcd_print_at("SMK:", 46, 2);
	if (btn_entree_4) lcd_print_at("AL", 70, 2);
	else lcd_print_at("OK", 70, 2);
	
	lcd_print_at("STATUS:", 0, 5);
	if (btn_entree_1 || btn_entree_2 || btn_entree_3 || btn_entree_4)
	lcd_print_at("AL", 42, 5);
	else
	lcd_print_at("OK", 42, 5);
}

void show_BigRoom_screen() {
	scan_all_buttons();
	lcd_clear();
	_delay_ms(10);
	
	lcd_print_at("BIGROOM", 28, 0);
	lcd_print_at("==============", 0, 1);
	
	lcd_print_at("IR:", 0, 2);
	if (btn_bigroom_1) lcd_print_at("AL", 18, 2);
	else lcd_print_at("OK", 18, 2); 
	
	lcd_print_at("VBR:", 0, 3);
	if (btn_bigroom_2) lcd_print_at("AL", 24, 3);
	else lcd_print_at("OK", 24, 3);
	
	lcd_print_at("SMK:", 0, 4);
	if (btn_bigroom_3) lcd_print_at("AL", 24, 4);
	else lcd_print_at("OK", 24, 4);
	
	lcd_print_at("STATUS:", 0, 5);
	if (btn_bigroom_1 || btn_bigroom_2 || btn_bigroom_3)
	lcd_print_at("AL", 42, 5);
	else
	lcd_print_at("OK", 42, 5);
}

void show_SmallRoom_screen() {
	scan_all_buttons();
	lcd_clear();
	_delay_ms(10);
	
	lcd_print_at("SMALLROOM", 28, 0);
	lcd_print_at("==============", 0, 1);
	
	lcd_print_at("IR:", 0, 2);
	if (btn_smallroom_1) lcd_print_at("AL", 18, 2);
	else lcd_print_at("OK", 18, 2);
	
	lcd_print_at("VBR:", 0, 3);
	if (btn_smallroom_2) lcd_print_at("AL", 24, 3);
	else lcd_print_at("OK", 24, 3);
	
	lcd_print_at("SMK:", 0, 4);
	if (btn_smallroom_3) lcd_print_at("AL", 24, 4);
	else lcd_print_at("OK", 24, 4);
	
	lcd_print_at("STATUS:", 0, 5);
	if (btn_smallroom_1 || btn_smallroom_2 || btn_smallroom_3)
	lcd_print_at("AL", 42, 5);
	else
	lcd_print_at("OK", 42, 5);
}

void show_main_menu() {
	scan_all_buttons();
	lcd_clear();
	_delay_ms(15);

	lcd_print_at("MAIN MENU", 12, 0);
	lcd_print_at("1.DOOR:", 0, 1);
	if (btn_door) {
		lcd_print_at("AL", 54, 1);
		} else {
		lcd_print_at("OK", 54, 1);
	}
	
	lcd_print_at("2.ENTREE:", 0, 2);
	if (btn_entree_1 || btn_entree_2 || btn_entree_3 || btn_entree_4) {
		lcd_print_at("AL", 54, 2);
		} else {
		lcd_print_at("OK", 54, 2);
	}
	
	lcd_print_at("3.BIGROOM:", 0, 3); // Печатаем название
	if (btn_bigroom_1 || btn_bigroom_2 || btn_bigroom_3) {
		lcd_print_at("AL", 60, 3);
		} else {
		lcd_print_at("OK", 60, 3);
	}
	
	lcd_print_at("4.SMALLROOM:", 0, 4);
	if (btn_smallroom_1 || btn_smallroom_2 || btn_smallroom_3) {
		lcd_print_at("AL", 72, 4);
		} else {
		lcd_print_at("OK", 72, 4);
	}
	
	lcd_print_at("0:NP", 10, 5);
	lcd_print_at("*:EXIT", 46, 5);
}

void show_second_menu() {
	scan_all_buttons();

	lcd_clear();
	_delay_ms(15); 

	lcd_print_at("MAIN MENU", 12, 0);

	lcd_print_at("5.WC:", 0, 1);
	
	if (btn_wc_1 || btn_wc_2){
		lcd_print_at("AL", 30, 1);
		} else {
		lcd_print_at("OK", 30, 1);
	}
	
	lcd_print_at("6.KITCHEN:", 0, 2);
	
	if (btn_kitchen_1 || btn_kitchen_2 || btn_kitchen_3){
		lcd_print_at("AL", 60, 2);
		} else {
		lcd_print_at("OK", 60, 2);
	}
	
	lcd_print_at("7.HALL:", 0, 3); 
	
	if (btn_hall_1 || btn_hall_2 || btn_hall_3){
		lcd_print_at("AL", 42, 3);
		} else {
		lcd_print_at("OK", 42, 3);
	}
	
	lcd_print_at("8.CORRIDOR:", 0, 4);
	
	if (btn_corridor_1 || btn_corridor_2){
		lcd_print_at("AL", 66, 4);
		} else {
		lcd_print_at("OK", 66, 4);
	}
	
	// === СТРОКА 5: Выход ===
	lcd_print_at("0:PRV", 10, 5);
	lcd_print_at("*:EXIT", 46, 5);
}

void show_WC_screen() {
	scan_all_buttons();
	lcd_clear();
	_delay_ms(10);
	
	lcd_print_at("WC", 28, 0);
	lcd_print_at("==============", 0, 1);
	
	lcd_print_at("VBR:", 0, 2);
	if (btn_wc_1) lcd_print_at("AL", 24, 2);
	else lcd_print_at("OK", 24, 2);
	
	lcd_print_at("SMK:", 0, 3);
	if (btn_wc_2) lcd_print_at("AL", 24, 3);
	else lcd_print_at("OK", 24, 3);
	
	lcd_print_at("STATUS:", 0, 5);
	if (btn_wc_1 || btn_wc_2)
	lcd_print_at("AL", 42, 5);
	else
	lcd_print_at("OK", 42, 5);
}

void show_Kitchen_screen() {
	scan_all_buttons();
	lcd_clear();
	_delay_ms(10);
	
	lcd_print_at("KITCHEN", 28, 0);
	lcd_print_at("==============", 0, 1);
	
	lcd_print_at("VBR:", 0, 2);
	if (btn_kitchen_1) lcd_print_at("AL", 24, 2);
	else lcd_print_at("OK", 24, 2);
	
	lcd_print_at("SMK:", 0, 3);
	if (btn_kitchen_2) lcd_print_at("AL", 24, 3);
	else lcd_print_at("OK", 24, 3);
	
	lcd_print_at("HT:", 0, 4);
	if (btn_kitchen_3) lcd_print_at("AL", 18, 4);
	else lcd_print_at("OK", 18, 4);
	
	lcd_print_at("STATUS:", 0, 5);
	if (btn_kitchen_1 || btn_kitchen_2 || btn_kitchen_3)
	lcd_print_at("AL", 42, 5);
	else
	lcd_print_at("OK", 42, 5);
}

void show_Hall_screen() {
	scan_all_buttons();
	lcd_clear();
	_delay_ms(10);
	
	lcd_print_at("HALL", 28, 0);
	lcd_print_at("==============", 0, 1);
	
	lcd_print_at("IR:", 0, 2);
	if (btn_hall_1) lcd_print_at("AL", 18, 2);
	else lcd_print_at("OK", 18, 2);
	
	lcd_print_at("VBR:", 0, 3);
	if (btn_hall_2) lcd_print_at("AL", 24, 3);
	else lcd_print_at("OK", 24, 3);
	
	lcd_print_at("SMK:", 0, 4);
	if (btn_hall_3) lcd_print_at("AL", 24, 4);
	else lcd_print_at("OK", 24, 4);
	
	lcd_print_at("STATUS:", 0, 5);
	if (btn_hall_1 || btn_hall_2 || btn_hall_3)
	lcd_print_at("AL", 42, 5);
	else
	lcd_print_at("OK", 42, 5);
}

void show_Corridor_screen() {
	scan_all_buttons();
	lcd_clear();
	_delay_ms(10);
	
	lcd_print_at("CORRIDOR", 28, 0);
	lcd_print_at("==============", 0, 1);
	
	lcd_print_at("IR:", 0, 2);
	if (btn_corridor_1) lcd_print_at("AL", 18, 2);
	else lcd_print_at("OK", 18, 2);
	
	lcd_print_at("SMK:", 0, 3);
	if (btn_corridor_2) lcd_print_at("AL", 24, 3);
	else lcd_print_at("OK", 24, 3);
	
	lcd_print_at("STATUS:", 0, 5);
	if (btn_corridor_1 || btn_corridor_2)
	lcd_print_at("AL", 42, 5);
	else
	lcd_print_at("OK", 42, 5);
}

const char* get_triggered_zone() {
	uint8_t active_count = 0;
	const char* name = "UNKNOWN";
	
	if (btn_door)       { active_count++; if(active_count==1) name = "DOOR"; }
	if (btn_entree_1)   { active_count++; if(active_count==1) name = "ENTREE IR"; }
	if (btn_entree_2)   { active_count++; if(active_count==1) name = "ENTREE VBR"; }
	if (btn_entree_3)   { active_count++; if(active_count==1) name = "ENTREE CMB"; }
	if (btn_entree_4)   { active_count++; if(active_count==1) name = "ENTREE SMK"; }
	if (btn_bigroom_1)  { active_count++; if(active_count==1) name = "BIGROOM IR"; }
	if (btn_bigroom_2)  { active_count++; if(active_count==1) name = "BIGROOM VBR"; }
	if (btn_bigroom_3)  { active_count++; if(active_count==1) name = "BIGROOM SMK"; }
	if (btn_smallroom_1){ active_count++; if(active_count==1) name = "SMALL IR"; }
	if (btn_smallroom_2){ active_count++; if(active_count==1) name = "SMALL VBR"; }
	if (btn_smallroom_3){ active_count++; if(active_count==1) name = "SMALL SMK"; }
	if (btn_wc_1)       { active_count++; if(active_count==1) name = "WC VBR"; }
	if (btn_wc_2)       { active_count++; if(active_count==1) name = "WC SMK"; }
	if (btn_kitchen_1)  { active_count++; if(active_count==1) name = "KITCHEN VBR"; }
	if (btn_kitchen_2)  { active_count++; if(active_count==1) name = "KITCHEN SMK"; }
	if (btn_kitchen_3)  { active_count++; if(active_count==1) name = "KITCHEN HEAT"; }
	if (btn_hall_1)     { active_count++; if(active_count==1) name = "HALL IR"; }
	if (btn_hall_2)     { active_count++; if(active_count==1) name = "HALL VBR"; }
	if (btn_hall_3)     { active_count++; if(active_count==1) name = "HALL SMK"; }
	if (btn_corridor_1) { active_count++; if(active_count==1) name = "CORR IR"; }
	if (btn_corridor_2) { active_count++; if(active_count==1) name = "CORR SMK"; }
	
	if (active_count == 0) return "NO SENSOR";
	if (active_count > 1)  return "MULTI ZONE"; // Если сработало >1 датчика
	return name;
}

void show_alarm_screen() {
	lcd_clear();
	lcd_print_at("!!! ALARM !!!", 2, 0);
	lcd_print_at("--------------", 0, 1);
	lcd_print_at("TRIGGERED:", 10, 3);
	
	const char* zone = get_triggered_zone();
	lcd_print_at(zone, 10, 4);
	
	lcd_print_at("--------------", 0, 5);
}

void show_status_msg_screen() {
	lcd_clear();
	lcd_print_at("SYSTEM", 18, 1);
	if (system_armed) {
		lcd_print_at("ARMED", 18, 2);
		lcd_print_at("PROTECT: ON", 8, 4);
		} else {
		lcd_print_at("DISARMED", 10, 2);
		lcd_print_at("PROTECT: OFF", 6, 4);
	}
}

void save_to_log(uint8_t zone) {
	LogEntry new_entry;
	new_entry.zone_id = zone;
	
	// Читаем предыдущее значение счетчика (чтобы не сбрасывать)
	// Но для простоты запишем просто номер зоны
	new_entry.event_count = 0;
	
	// Записываем в EEPROM по индексу
	eeprom_update_block(&new_entry, &event_log[log_index], sizeof(LogEntry));
	
	// Сдвигаем индекс (0 -> 1 -> 2 -> 3 -> 4 -> 0 ...)
	log_index++;
	if (log_index >= 5) log_index = 0;
}

void show_log_screen() {
	lcd_clear();
	lcd_print_at("EVENT LOG", 12, 0);
	lcd_print_at("--------------", 0, 1);

	// Читаем данные из EEPROM и выводим на экран
	// Выведем последние 4 записи
	for (uint8_t i = 0; i < 4; i++) {
		LogEntry entry;
		eeprom_read_block(&entry, &event_log[i], sizeof(LogEntry));
		
		if (entry.zone_id == 0 && entry.event_count == 0) continue;

		char buf[10];
		// Формируем строку: "Z:01" (Zone 1)
		sprintf(buf, "Z:%02d", entry.zone_id);
		lcd_print_at(buf, 0, 2 + i);
	}
	
	lcd_print_at("*:EXIT", 40, 5);
}

int main(void) {
	lcd_init();
	_delay_ms(200);
	
	keypad_init();
	door_btn_init();
	mux_init1();
	mux_init2();
	
	lcd_clear();
	_delay_ms(50);
	
	show_auth_screen();
	char buffer[10] = "";
	uint8_t idx = 0;
	uint8_t current_screen = 0; 
	
	while (1) {
		char key = keypad_get_key();
		
		uint8_t any_alert = btn_door || btn_entree_1 || btn_entree_2 || btn_entree_3 || btn_entree_4 ||
		btn_bigroom_1 || btn_bigroom_2 || btn_bigroom_3 ||
		btn_smallroom_1 || btn_smallroom_2 || btn_smallroom_3 ||
		btn_wc_1 || btn_wc_2 ||
		btn_kitchen_1 || btn_kitchen_2 || btn_kitchen_3 ||
		btn_hall_1 || btn_hall_2 || btn_hall_3 ||
		btn_corridor_1 || btn_corridor_2;

		if (system_armed && any_alert && !prev_alert_state && !alarm_screen_active) {
			if (current_screen != 0 && current_screen != 20) {
				prev_screen = current_screen; 
			}
			
			 uint8_t triggered_zone = 99; 
			 if (btn_door)          triggered_zone = 0;
			 else if (btn_entree_1) triggered_zone = 1;
			 else if (btn_entree_2) triggered_zone = 2;
			 else if (btn_entree_3) triggered_zone = 3;
			 else if (btn_entree_4) triggered_zone = 4;
			 else if (btn_bigroom_1) triggered_zone = 5;
			 else if (btn_bigroom_2) triggered_zone = 6;
			 else if (btn_bigroom_3) triggered_zone = 7;
			 else if (btn_smallroom_1) triggered_zone = 8;
			 else if (btn_smallroom_2) triggered_zone = 9;
			 else if (btn_smallroom_3) triggered_zone = 10;
			 else if (btn_wc_1)     triggered_zone = 11;
			 else if (btn_wc_2)     triggered_zone = 12;
			 else if (btn_kitchen_1) triggered_zone = 13;
			 else if (btn_kitchen_2) triggered_zone = 14;
			 else if (btn_kitchen_3) triggered_zone = 15;
			 else if (btn_hall_1)   triggered_zone = 16;
			 else if (btn_hall_2)   triggered_zone = 17;
			 else if (btn_hall_3)   triggered_zone = 18;
			 else if (btn_corridor_1) triggered_zone = 19;
			 else if (btn_corridor_2) triggered_zone = 20;

			save_to_log(triggered_zone);
			
			alarm_screen_active = 1;
			alarm_timer = ALARM_ITERATIONS;
			show_alarm_screen();
		}
		prev_alert_state = any_alert;  
		
		if (alarm_screen_active) {
			if (alarm_timer > 0) {
				alarm_timer--;
				} else {
				alarm_screen_active = 0;
				current_screen = prev_screen;
				switch (current_screen) {
					case 1: show_door_screen(); break;
					case 2: show_Entree_screen(); break;
					case 3: show_BigRoom_screen(); break;
					case 4: show_SmallRoom_screen(); break;
					case 5: show_WC_screen(); break;
					case 6: show_Kitchen_screen(); break;
					case 7: show_Hall_screen(); break;
					case 8: show_Corridor_screen(); break;
					case 9: show_second_menu(); break;
					case 10: show_main_menu(); break;
				}
			}
			_delay_ms(10);
			continue;
		}
		
		if (status_msg_active) {
			if (status_msg_timer > 0) {
				status_msg_timer--;
				} else {
				status_msg_active = 0;
				current_screen = prev_screen;
				switch (current_screen) {
					case 1: show_door_screen(); break;
					case 2: show_Entree_screen(); break;
					case 3: show_BigRoom_screen(); break;
					case 4: show_SmallRoom_screen(); break;
					case 5: show_WC_screen(); break;
					case 6: show_Kitchen_screen(); break;
					case 7: show_Hall_screen(); break;
					case 8: show_Corridor_screen(); break;
					case 9: show_second_menu(); break;
					case 10: show_main_menu(); break;
					default: show_auth_screen(); break;
				}
			}
			_delay_ms(10);
			continue;
		}
		
		// === Экран авторизации ===
		if (current_screen == 0) {
			if (key >= '0' && key <= '9') {
				if (idx < 9) {
					buffer[idx] = key;
					idx++;
					buffer[idx] = '\0';
					lcd_set_addr(0, 5);
					for (uint8_t i = 0; i < idx; i++) lcd_char(buffer[i]);
				}
			}
			else if (key == '*') {
				idx = 0;
				memset(buffer, 0, sizeof(buffer));
				show_auth_screen();
			}
			else if (key == '#') {
				buffer[idx] = '\0';
				if (strcmp(buffer, CORRECT_PASS) == 0) {
					system_armed = 0;
					current_screen = 10;  // Главное меню
					show_main_menu();
					} else {
					lcd_set_addr(0, 5);
					lcd_print_at("WRONG!     ", 0, 5);
					_delay_ms(800);
					idx = 0;
					memset(buffer, 0, sizeof(buffer));
					show_auth_screen();
				}
			}
			key = 0;
		}
		
		
		// === Экран двери ===
		else if (current_screen == 1) {
			if (key == '*') {
				current_screen = 10;
				show_main_menu();
			}else{show_door_screen();}
			_delay_ms(100);
		}
		
		// === Экран ИК-датчиков ===
		else if (current_screen == 2) {
			if (key == '*') {
				current_screen = 10;
				show_main_menu();
			}else{show_Entree_screen();}
				 if (key == '#') {
					system_armed = !system_armed;          
					prev_screen = current_screen;          
					current_screen = SCREEN_STATUS_MSG;    
					status_msg_active = 1;                 
					status_msg_timer = STATUS_MSG_ITERATIONS;
					show_status_msg_screen();              
				}
			_delay_ms(100);
		}
		else if (current_screen == 3) {
			if (key == '*') {
				current_screen = 10;
				show_main_menu();
			}else{show_BigRoom_screen();};
				if (key == '#') {
					system_armed = !system_armed;         
					prev_screen = current_screen;          
					current_screen = SCREEN_STATUS_MSG;   
					status_msg_active = 1;                 
					status_msg_timer = STATUS_MSG_ITERATIONS;
					show_status_msg_screen();              
				}
			_delay_ms(100);
		}
		else if (current_screen == 4) {
			if (key == '*') {
				current_screen = 10;
				show_main_menu();
			}else{show_SmallRoom_screen();};
				if (key == '#') {
					system_armed = !system_armed;          
					prev_screen = current_screen;          
					current_screen = SCREEN_STATUS_MSG;    
					status_msg_active = 1;                 
					status_msg_timer = STATUS_MSG_ITERATIONS;
					show_status_msg_screen();              
				}
			_delay_ms(100);
		}
		
		else if (current_screen == 5) {
			if (key == '*') {
				current_screen = 9;
				show_second_menu();
			}else{show_WC_screen();}
				if (key == '#') {
					system_armed = !system_armed;          
					prev_screen = current_screen;          
					current_screen = SCREEN_STATUS_MSG;    
					status_msg_active = 1;                 
					status_msg_timer = STATUS_MSG_ITERATIONS;
					show_status_msg_screen();              
				}
			_delay_ms(100);
		}
		
		else if (current_screen == 6) {
			if (key == '*') {
				current_screen = 9;
				show_second_menu();
			}else{show_Kitchen_screen();}
				if (key == '#') {
					system_armed = !system_armed;          
					prev_screen = current_screen;          
					current_screen = SCREEN_STATUS_MSG;    
					status_msg_active = 1;                 
					status_msg_timer = STATUS_MSG_ITERATIONS;
					show_status_msg_screen();              
				}
			_delay_ms(100);
		}
		else if (current_screen == 7) {
			if (key == '*') {
				current_screen = 9;
				show_main_menu();
			}else{show_Hall_screen();}
				if (key == '#') {
					system_armed = !system_armed;          
					prev_screen = current_screen;          
					current_screen = SCREEN_STATUS_MSG;    
					status_msg_active = 1;                 
					status_msg_timer = STATUS_MSG_ITERATIONS;
					show_status_msg_screen();              
				}
			_delay_ms(100);
		}
		else if (current_screen == 8) {
			if (key == '*') {
				current_screen = 9;
				show_main_menu();
			}else{show_Corridor_screen();}
				if (key == '#') {
					system_armed = !system_armed;          
					prev_screen = current_screen;          
					current_screen = SCREEN_STATUS_MSG;    
					status_msg_active = 1;                 
					status_msg_timer = STATUS_MSG_ITERATIONS;
					show_status_msg_screen();              
				}
			_delay_ms(100);
		}
		else if (current_screen == 11) {
			if (key == '*') {
				current_screen = 10;      
				show_main_menu();
				} else {
				show_log_screen();       
			}
			_delay_ms(100);
		}
		// === Второе меню (страница 2) ===
		else if (current_screen == 9) {
			if (key == '5') {
				current_screen = 5;
				show_WC_screen();
			}
			else if (key == '6') {
				current_screen = 6;
				show_Kitchen_screen();
			}
			else if (key == '7') {
				current_screen = 7;
				show_Hall_screen();
			}
			else if (key == '8') {
				current_screen = 8;
				show_Corridor_screen();
			}
			else if (key == '9') {
				current_screen = 11;
				show_log_screen();
			}
			else if (key == '0') {
				current_screen = 10;
				show_main_menu();
			}
			else if (key == '*') {
				current_screen = 0;
				system_armed = 1;
				idx = 0;
				memset(buffer, 0, sizeof(buffer));
				show_auth_screen();
			}
			else if (key == '#') {
				system_armed = !system_armed;          
				prev_screen = current_screen;         
				current_screen = SCREEN_STATUS_MSG;    
				status_msg_active = 1;                 
				status_msg_timer = STATUS_MSG_ITERATIONS;
				show_status_msg_screen();              
			}
			else {
				show_second_menu();
			}
			_delay_ms(100);
		}
		
		// === Главное меню ===
		else if (current_screen == 10) {
			if (key == '1') {
				current_screen = 1;
				show_door_screen();
			}
			else if (key == '2') {
				current_screen = 2;
				show_Entree_screen();
			}
			else if (key == '3') {
				current_screen = 3;
				show_BigRoom_screen();
			}
			else if (key == '4') {
				current_screen = 4;
				show_SmallRoom_screen();
			}
			else if (key == '9') {
				current_screen = 11;
				show_log_screen();
			}
			else if (key == '0') {
				current_screen = 9;
				show_second_menu();
			}
			else if (key == '*') {
				current_screen = 0;
				system_armed = 1;
				idx = 0;
				memset(buffer, 0, sizeof(buffer));
				show_auth_screen();
			}
			else if (key == '#') {
				system_armed = !system_armed;          
				prev_screen = current_screen;          
				current_screen = SCREEN_STATUS_MSG;    
				status_msg_active = 1;                 
				status_msg_timer = STATUS_MSG_ITERATIONS;
				show_status_msg_screen();             
			}
			static uint16_t alert_counter = 0;
			if (++alert_counter > 20) {
				alert_counter = 0;
				scan_all_buttons();
				lcd_set_addr(0, 1);
				
				if (btn_door) {
					lcd_print_at("AL", 54, 1); 
					} else {
					lcd_print_at("OK", 54, 1);
				}
				
				// Существующие обновления (строки 2-4)
				lcd_set_addr(0, 2);
				if (btn_entree_1 || btn_entree_2 || btn_entree_3 || btn_entree_4) {
					lcd_print_at("AL", 54, 2);
					} else {
					lcd_print_at("OK", 54, 2);
				}
				if(btn_bigroom_1 || btn_bigroom_2 || btn_bigroom_3) {
					lcd_print_at("AL", 60, 3);
					} else {
					lcd_print_at("OK", 60, 3);
				}
				if(btn_smallroom_1 || btn_smallroom_2 || btn_smallroom_3) {
					lcd_print_at("AL", 72, 4);
					} else {
					lcd_print_at("OK", 72, 4);
				}
			}
			_delay_ms(10);
		}	 	
		_delay_ms(10);
	}
}