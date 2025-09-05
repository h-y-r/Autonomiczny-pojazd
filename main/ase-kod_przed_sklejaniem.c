//pamiętaj o odkomentowaniu takich rzeczy jak hall, dostosowywania pozycji pojazdu do kierunku, warunek początkowy (start)

#include <stdio.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h" 
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/gpio_filter.h"
#include "driver/gptimer.h"		// timer
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "host/ble_gatt.h"
#include "driver/adc.h"
#include <unistd.h>
#include "esp_adc/adc_oneshot.h"
#include "driver/mcpwm.h"		// biblioteka silników
#include "portmacro.h"
#include "soc/mcpwm_periph.h"	// -//-
#include <string.h>
#include "driver/pulse_cnt.h"	// licznik impulsów do czujnika szczelinowego
#include <sys/time.h>			// ustawianie czasu rtc
#include <time.h>				// zliczanie czasu z rtc
#include <math.h>

#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"
#include "nimble/ble.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "nvs_flash.h"
#include "sdkconfig.h"
#include <stdbool.h>
#include "esp_timer.h"

#define TAG "NimBLE_Beacon"
#define DEVICE_NAME "NimBLE_Beacon"


void ble_uart_send(const uint8_t *data, size_t len);
void ble_store_config_init(void);
void adv_init(void);
int gap_init(void);

inline static void format_addr(char *addr_str, uint8_t addr[]);
static void start_advertising(void);
static int uart_rx_cb(uint16_t conn_handle, uint16_t attr_handle,
                      struct ble_gatt_access_ctxt *ctxt, void *arg);
static int uart_tx_cb(uint16_t conn_handle, uint16_t attr_handle,
                      struct ble_gatt_access_ctxt *ctxt, void *arg);

static uint8_t own_addr_type;
static uint8_t addr_val[6] = {0};
static uint16_t conn_handle_global = BLE_HS_CONN_HANDLE_NONE;
static uint16_t tx_handle;


#define TRIGGER0 18		// czujnik lewy
#define TRIGGER1 15		// czujnik lewy przedni
#define TRIGGER2 12		// czujnik przedni środkowy
#define TRIGGER3 1		// czujnik prawy przedni
#define TRIGGER4 4		// czujnik prawy
#define ECHO0 33
#define ECHO1 16
#define ECHO2 13
#define ECHO3 9
#define ECHO4 5
#define ODB0_GPIO 34      			// czujnik lewy
#define ODB1_GPIO 17      			// czujnik lewy przedni
#define ODB2_GPIO 14      			// czujnik przedni środkowy
#define ODB3_GPIO 11      			// czujnik prawy przedni
#define ODB4_GPIO 2      			// czujnik prawy
#define ODB_KAT_GPIO 10 			// gpio dla czujnika odbiciowego katowego
#define HALL_GPIO 8    				// gpio dla czujnika halla

#define ODB_KAT_ADC ADC1_CHANNEL_9             // gpio dla czujnika odbiciowego katowego
#define HALL_ADC ADC1_CHANNEL_7                    // gpio dla czujnika halla

#define OUTPUT_PINS (1ULL << TRIGGER0) | (1ULL << TRIGGER1) | (1ULL << TRIGGER2) | (1ULL << TRIGGER3) | (1ULL << TRIGGER4)
#define INPUT_PINS (1ULL << ECHO0) | (1ULL << ECHO1) | (1ULL << ECHO2) | (1ULL << ECHO3) | (1ULL << ECHO4)

#define PWM_MOST_IN1 40
#define PWM_MOST_IN2 39
#define PWM_MOST_IN3 38
#define PWM_MOST_IN4 37
#define PWM_FREQ 1000 // 1 kHz

#define SZCZEL_GPIO 41 				// gpio dla czujnika szczelinowego (na esp devkitv1 nie dziala dla gpio18)
#define PCNT_LOW_LIMIT  -1
#define PCNT_HIGH_LIMIT 10240 // liczy do 5120 cm, czyli 51 m

#define HALL_SAMPLE_COUNT 5
#define HALL_THRESHOLD 170
#define HALL_CONSECUTIVE 3

#define ODB_THRESHOLD 69

#define RIGHT_90DEG 21
#define LEFT_90DEG 21
#define RIGHT_180DEG 38

float travelled_distance;
float prev_distance = 0;

bool start_driving = 0;
time_t driving_time;
	
#define INA219_ADDR 0x40
#define INA219_CONFIG_REG_ADDR 0
#define INA219_SHUNTVOLTAGE_REG_ADDR 1
#define INA219_BUSVOLTAGE_REG_ADDR 2
#define INA219_POWER_REG_ADDR 3
#define INA219_CURRENT_REG_ADDR 4
#define INA219_CALIBRATION_REG_ADDR 5
#define INA219_READ_INTERVAL_MS 100
#define INA219_TIMEOUT_MS 20
#define INA219_CONFIG_MSB 0b00111111
#define INA219_CONFIG_LSB 0b11111111

// Wartość kalibracji monitora zasilania dla zakresu 32 V i 2 A:
#define INA219_CALIBRATION_MSB 0b0010000
#define INA219_CALIBRATION_LSB 0b00000000

#define DELAY_MS 1000    			//czas miedzy pomiarami

typedef struct{
    double x;
    double y;
} Point;

enum stan{
    OMIJANIE_LEWO = 0,
    STOP = 1,
    OMIJANIE_PRAWO = 2,
    AWARYJNY_START = 3,
    AWARYJNY_JAZDA_LEWO = 4,
    AWARYJNY_JAZDA_PRAWO = 5,
    AWARYJNY_OMIJANIE_LEWO = 6,
    AWARYJNY_OMIJANIE_PRAWO = 7,
    AWARYJNY_ROWNOLEGLY_BOK = 8,
    PROSTO = 12
};

bool start_omijania = true;

double funkcja_trasy(double);
bool start = true;
bool przeszkoda_z_lewej = false;
bool przeszkoda_z_lewej_ii = false;

volatile uint64_t Echo_timestamp = 0;
volatile uint64_t Echo_timestamp_rising = 0;

pcnt_unit_handle_t pcnt_unit = NULL;

int16_t Bus_voltage_raw = 0;
int16_t Current_draw_raw = 0;
int16_t Average_power_raw = 0;

// Napięcie w miliwoltach:
uint32_t Bus_voltage = 0;

// Natężenie prądu w miliamperach:
int32_t Current_draw = 0;

// Moc w miliwatach:
uint32_t Average_power = 0;

// Zużyta energia w milidżulach:
uint32_t Total_energy = 0.0;

uint16_t kat_powrotu;
uint8_t tick_powrotu;
int szczel_state_interrupt;

bool omijanie = false;
bool omijanie_prawo = false;
bool poczatek_omijania = true;
bool parzysta_liczba_skretow = true;
uint8_t turn90 = 19;
uint8_t turn180 = 38;
uint8_t turn4_75 = 1; 
signed int tickCount = 0;
float obecny_obrot = 0;
bool countReset = true;
bool override = false;
enum stan akcja = PROSTO;
uint8_t tick_start;
int prev_motors_state;

int Wolna_lewa = 0;

double kat_do_mety = 50;
Point pozycja = {0.0,0.0};
uint16_t kat_startu;

bool awaria_wyznaczono_kierunek = 0;
bool jazda_w_lewo = 0;
bool jazda_w_prawo = 0;


        bool przeszkoda_na_rogu[5] = {0,0,0,0,0};
        int pnr_pomiary[5][4] = {{0,0,0,0},{0,0,0,0},{0,0,0,0},{0,0,0,0}, {0,0,0,0}};
		int pnrp_i[5] = {0,0,0,0,0};
        bool przesz_po_lewej = 0;
        bool przesz_po_prawej = 0;	
        bool przejscie = 0;

typedef enum {
    SENSOR_0,
    SENSOR_1,
    SENSOR_2,
    SENSOR_3,
    SENSOR_4,
    NUMBER_OF_SENSORS
} SensorNumber;

typedef struct Ultrasonic_data_struct {
    uint32_t Current_sensor;
    uint64_t Distance[5];
    gpio_num_t Echo_pins[5];
    gpio_num_t Trigger_pins[5];
    gptimer_handle_t Trigger_timer;
    gptimer_handle_t Ultrasonic_timer;
} Ultrasonic_data_t;

double funkcja_trasy(double angle){
    return tan(angle*M_PI/180.0);   
}

void usuwanie_tickow_skret(signed int* roznica, signed int stary_start){
    pcnt_unit_get_count(pcnt_unit, roznica);
    *roznica = *roznica - stary_start;
}

// Funkcja obsługi przerwania licznika, rozpoczynająca impuls "trigger" czujnika ultradźwiękowego:
static bool Periodic_handler(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *Data_struct) {
    gpio_set_level(((Ultrasonic_data_t*)Data_struct)->Trigger_pins[((Ultrasonic_data_t*)Data_struct)->Current_sensor], 1);
    gptimer_stop(((Ultrasonic_data_t*)Data_struct)->Trigger_timer);
    gptimer_set_raw_count(((Ultrasonic_data_t*)Data_struct)->Trigger_timer, 0ULL);
    gptimer_start(((Ultrasonic_data_t*)Data_struct)->Trigger_timer);
    return 0;
}

// Funkcja obsługi przerwania licznika kończąca impuls "trigger" czujnika ultradźwiękowego:
static bool Oneshot_handler(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *Data_struct) {
    gpio_set_level(((Ultrasonic_data_t*)Data_struct)->Trigger_pins[((Ultrasonic_data_t*)Data_struct)->Current_sensor], 0);
    return 0;
}

// Funkcja obsługi przerwania pinów IO, pozwalająca na pomiar czasu trwania impulsu "echo" i zmianę czujnika:
static void IO_Handler(void *Data_struct) {
    gptimer_get_raw_count(((Ultrasonic_data_t*)Data_struct)->Ultrasonic_timer, &Echo_timestamp);
    if(gpio_get_level(((Ultrasonic_data_t*)Data_struct)->Echo_pins[((Ultrasonic_data_t*)Data_struct)->Current_sensor]))
    {
        Echo_timestamp_rising = Echo_timestamp;
    }
    else
    {
            ((Ultrasonic_data_t*)Data_struct)->Distance[((Ultrasonic_data_t*)Data_struct)->Current_sensor] = Echo_timestamp - Echo_timestamp_rising;
            // if(((Ultrasonic_data_t*)Data_struct)->Current_sensor == 0)
            // {
            //     if(((Ultrasonic_data_t*)Data_struct)->Distance[((Ultrasonic_data_t*)Data_struct)->Current_sensor]/58.0 >= 50)
            //     {
            //         Wolna_lewa++;
            //     }
            //     else
            //     {
            //         Wolna_lewa = 0;
            //     } 
            // }
//            if((((Ultrasonic_data_t *)Data_struct)->Current_sensor == 0 ||((Ultrasonic_data_t *)Data_struct)->Current_sensor == 4)&&((Ultrasonic_data_t*)Data_struct)->Distance[((Ultrasonic_data_t*)Data_struct)->Current_sensor]/58<50){
//                przeszkoda_z_lewej = true;
//            }
            switch(akcja) {
//                case PROSTO:
////                    if((((Ultrasonic_data_t*)Data_struct)->Current_sensor > 2) || (((Ultrasonic_data_t*)Data_struct)->Current_sensor == 0))
////                    {
////                        ((Ultrasonic_data_t*)Data_struct)->Current_sensor = 1;
////                    }
////                    else
////                    {
////                        (((Ultrasonic_data_t*)Data_struct)->Current_sensor)++;
////                    }
//                    if((((Ultrasonic_data_t *)Data_struct)->Current_sensor == 0)&&((Ultrasonic_data_t*)Data_struct)->Distance[((Ultrasonic_data_t*)Data_struct)->Current_sensor]/58<50){
//			        	przesz_po_lewej = true;
//					}
//					else 
//					{
//						przesz_po_lewej = false;
//					}
//					if((((Ultrasonic_data_t *)Data_struct)->Current_sensor == 4 )&&((Ultrasonic_data_t*)Data_struct)->Distance[((Ultrasonic_data_t*)Data_struct)->Current_sensor]/58<50){
//			          przesz_po_prawej = true;
//					}
//					else 
//					{
//						przesz_po_prawej = false;
//					}
					
//                    if((((Ultrasonic_data_t*)Data_struct)->Current_sensor < 4) && (((Ultrasonic_data_t*)Data_struct)->Current_sensor > 0) && ((Ultrasonic_data_t*)Data_struct)->Distance[((Ultrasonic_data_t*)Data_struct)->Current_sensor]/58<20)
//                    {
//						przejscie = true;
//					}
//                break;
//
				case OMIJANIE_LEWO:
					if((((Ultrasonic_data_t *)Data_struct)->Current_sensor == 0) && ((Ultrasonic_data_t*)Data_struct)->Distance[((Ultrasonic_data_t*)Data_struct)->Current_sensor]/58<50)
					{
		                przeszkoda_z_lewej = true;
		            }
		            if(((Ultrasonic_data_t*)Data_struct)->Current_sensor == 4)
                    {
                        ((Ultrasonic_data_t*)Data_struct)->Current_sensor = 0;
                    }
                    else
                    {
                        (((Ultrasonic_data_t*)Data_struct)->Current_sensor)++;
                    }
				break;
				
				case OMIJANIE_PRAWO:
					if((((Ultrasonic_data_t *)Data_struct)->Current_sensor == 4) && ((Ultrasonic_data_t*)Data_struct)->Distance[((Ultrasonic_data_t*)Data_struct)->Current_sensor]/58<50)
					{
		                przeszkoda_z_lewej = true;
		            }
		            if(((Ultrasonic_data_t*)Data_struct)->Current_sensor == 4)
                    {
                        ((Ultrasonic_data_t*)Data_struct)->Current_sensor = 0;
                    }
                    else
                    {
                        (((Ultrasonic_data_t*)Data_struct)->Current_sensor)++;
                    }
				break;
                default:
                	//zapisz pomiary w pnr_pomiary
                	//jeśli żadna z wartości nie będzie zerem to zacznij porównywanie
//                	pnr_pomiary[((Ultrasonic_data_t *)Data_struct)->Current_sensor][pnrp_i[((Ultrasonic_data_t *)Data_struct)->Current_sensor]]=((Ultrasonic_data_t*)Data_struct)->Distance[((Ultrasonic_data_t*)Data_struct)->Current_sensor]/58;
//                	if(pnrp_i[((Ultrasonic_data_t *)Data_struct)->Current_sensor] > 4)
//                	{
//						pnrp_i[((Ultrasonic_data_t *)Data_struct)->Current_sensor] = 0;
//					}
//					else
//					{
//						pnrp_i[((Ultrasonic_data_t *)Data_struct)->Current_sensor]++;
//					}
//					
//					for (int r = 0; r < 5; r++) {
//				        int min_so_far = pnr_pomiary[r][0];
//				        int max_diff = -2147483648; // bardzo mała liczba
//				
//				        for (int c = 1; c < 4; c++) {
//				            int val = pnr_pomiary[r][c];
//				            int diff = val - min_so_far;
//				
//				            if (diff > max_diff) {
//				                max_diff = diff;
//				            }
//				
//				            if (val < min_so_far) {
//				                min_so_far = val;
//				            }
//				        }
//				
//				        if(max_diff<10)
//				        {
//							przeszkoda_na_rogu[((Ultrasonic_data_t *)Data_struct)->Current_sensor] = 0;
//						}
//						else 
//						{
//							przeszkoda_na_rogu[((Ultrasonic_data_t *)Data_struct)->Current_sensor] = 1;
//						}
//				    }

//					for(int i = 1; i<4; i++){
//                        if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
//                            sterowanie_silnikami("stop");
//                    		vTaskDelay(250/portTICK_PERIOD_MS);
//                            przejscie = true;
//                        }
//                    }
					
					
                    if(((Ultrasonic_data_t*)Data_struct)->Current_sensor == 4)
                    {
                        ((Ultrasonic_data_t*)Data_struct)->Current_sensor = 0;
                    }
                    else
                    {
                        (((Ultrasonic_data_t*)Data_struct)->Current_sensor)++;
                    }
//                    printf("pomiar czujnika %lu", ((Ultrasonic_data_t*)Data_struct)->Current_sensor);
                break;
            }
    }
}
int compare (const void * a, const void * b)
{
  return ( *(int*)a - *(int*)b );
}

void I2C_Task(void *pvParameter)
{
    uint8_t I2C_TX_buffer[3];
    uint8_t I2C_RX_buffer[2];

    // Inicjalizacja kontrolera I2C:
    i2c_master_bus_handle_t I2C_Bus_handle = NULL;
    i2c_master_bus_config_t I2C_Master_config = {
        .i2c_port = -1,
        .sda_io_num = 6,
        .scl_io_num = 7,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .intr_priority = 0,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_new_master_bus(&I2C_Master_config, &I2C_Bus_handle);

    i2c_master_dev_handle_t I2C_Device_handle = NULL;
    i2c_device_config_t I2C_Device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = INA219_ADDR,
        .scl_speed_hz = 100000,
    };
    i2c_master_bus_add_device(I2C_Bus_handle, &I2C_Device_config, &I2C_Device_handle);

    // Konfiguracja układu INA219:
    I2C_TX_buffer[0] = INA219_CONFIG_REG_ADDR;
    I2C_TX_buffer[1] = INA219_CONFIG_MSB;
    I2C_TX_buffer[2] = INA219_CONFIG_LSB;
    i2c_master_transmit(I2C_Device_handle, I2C_TX_buffer, 3, INA219_TIMEOUT_MS);

    I2C_TX_buffer[0] = INA219_CALIBRATION_REG_ADDR;
    I2C_TX_buffer[1] = INA219_CALIBRATION_MSB;
    I2C_TX_buffer[2] = INA219_CALIBRATION_LSB;
    i2c_master_transmit(I2C_Device_handle, I2C_TX_buffer, 3, INA219_TIMEOUT_MS);

    vTaskDelay(INA219_READ_INTERVAL_MS / portTICK_PERIOD_MS);

    while(1)
    {
        // Odczyt średniej mocy pobieranej przez system:
        I2C_TX_buffer[0] = INA219_POWER_REG_ADDR;
        i2c_master_transmit(I2C_Device_handle, I2C_TX_buffer, 1, INA219_TIMEOUT_MS);
        i2c_master_receive(I2C_Device_handle, I2C_RX_buffer, 2, INA219_TIMEOUT_MS);
        Average_power_raw = ((I2C_RX_buffer[0]) << 8) | (I2C_RX_buffer[1]);

        // Odczyt napięcia zasilania systemu:
        I2C_TX_buffer[0] = INA219_BUSVOLTAGE_REG_ADDR;
        i2c_master_transmit(I2C_Device_handle, I2C_TX_buffer, 1, INA219_TIMEOUT_MS);
        i2c_master_receive(I2C_Device_handle, I2C_RX_buffer, 2, INA219_TIMEOUT_MS);
        Bus_voltage_raw = (((I2C_RX_buffer[0]) << 8) | (I2C_RX_buffer[1])) >> 3;

        // Odczyt średniego natężenia prądu zasilania:
        I2C_TX_buffer[0] = INA219_CURRENT_REG_ADDR;
        i2c_master_transmit(I2C_Device_handle, I2C_TX_buffer, 1, INA219_TIMEOUT_MS);
        i2c_master_receive(I2C_Device_handle, I2C_RX_buffer, 2, INA219_TIMEOUT_MS);
        Current_draw_raw = ((I2C_RX_buffer[0]) << 8) | (I2C_RX_buffer[1]);

        Average_power = Average_power_raw * 2;
        Bus_voltage = Bus_voltage_raw * 4;
        Current_draw = Current_draw_raw / 10;

        // Aktualizacja wartości zużytej dotąd energii (całkowanie metodą prostokątów z wartościowaniem dla górnej granicy przedziału):
        Total_energy = Total_energy + Average_power * INA219_READ_INTERVAL_MS / 1000;
        vTaskDelay(INA219_READ_INTERVAL_MS / portTICK_PERIOD_MS);
    }
}

void mcpwm_init_mostek_h()
{
    mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0A, PWM_MOST_IN1);
    mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0B, PWM_MOST_IN2);
    mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM1A, PWM_MOST_IN3);
    mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM1B, PWM_MOST_IN4);

    mcpwm_config_t pwm_config = {
        .frequency = PWM_FREQ,
        .cmpr_a = 0.0f,     // duty cycle dla kanału A (0%)
        .cmpr_b = 0.0f,     // duty cycle dla kanału B (0%)
        .counter_mode = MCPWM_UP_COUNTER,
        .duty_mode = MCPWM_DUTY_MODE_0,
    };
    // inicjalizacja timerów MCPWM
    mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_0, &pwm_config);
    mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_1, &pwm_config);
    
    // wartości początkowe dla kierunków silników
    mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_UNIT_0, MCPWM_OPR_A);
    mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_UNIT_0, MCPWM_OPR_B);
    mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_UNIT_1, MCPWM_OPR_A);
    mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_UNIT_1, MCPWM_OPR_B);

}
int pus_motors_cnt = 0;
void sterowanie_silnikami(const char* kierunek)
{
	if (strcmp(kierunek, "przod") == 0) {
//		if(prev_motors_state != 0)
//		{
//			pus_motors_cnt = 0;
//		}
//		if(pus_motors_cnt < 200)
//		{
			//jedzie prosto przed rozpędzeniem się silników
			mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, MCPWM_DUTY_MODE_1);
	        mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, 43);		//lewy
	        mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_UNIT_0, MCPWM_OPR_A);
			mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_A, MCPWM_DUTY_MODE_0);
	        mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_A, 54);		//prawy
	        mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_UNIT_1, MCPWM_OPR_B);
//	        pus_motors_cnt++;
			//kiedy się rozkręci to skręca w prawo, że przejeżdża dłuższy odcinek trasy o 1 kratkę w prawo
//		}
//		else
//		{
//			// jedzie prosto po rozpędzeniu się silników
//			mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, MCPWM_DUTY_MODE_1);
//	        mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, 45);		//lewy
//	        mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_UNIT_0, MCPWM_OPR_A);
//			mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_A, MCPWM_DUTY_MODE_0);
//	        mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_A, 54);		//prawy
//	        mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_UNIT_1, MCPWM_OPR_B);
//		}
        prev_motors_state = 0;

    } else if (strcmp(kierunek, "tyl") == 0) {
		mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, MCPWM_DUTY_MODE_0);
        mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, 85);
        mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_UNIT_0, MCPWM_OPR_B);
		mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_B, MCPWM_DUTY_MODE_1);
        mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_B, 67);
        mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_UNIT_1, MCPWM_OPR_A);
        prev_motors_state = 1;

    } else if (strcmp(kierunek, "lewo") == 0) {
		//lewo dla nierozgrzanych silników
//		mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, MCPWM_DUTY_MODE_0);
//        mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, 46);
//        mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_UNIT_0, MCPWM_OPR_B);
//        mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_A, MCPWM_DUTY_MODE_0);
//        mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_A, 48);
//        mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_UNIT_1, MCPWM_OPR_B);
		
		mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, MCPWM_DUTY_MODE_0);
        mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, 46);
        mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_UNIT_0, MCPWM_OPR_B);
        mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_A, MCPWM_DUTY_MODE_0);
        mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_A, 48);
        mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_UNIT_1, MCPWM_OPR_B);
        prev_motors_state = 2;
        
    } else if (strcmp(kierunek, "prawo") == 0) { // dziala więc nie będę się czepiać //było 75x2
		//prawo dla nierozgrzanych silników
//	      mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, MCPWM_DUTY_MODE_1);
//        mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, 50);
//        mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_UNIT_0, MCPWM_OPR_A);
//        mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_B, MCPWM_DUTY_MODE_1);
//        mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_B, 50);
//        mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_UNIT_1, MCPWM_OPR_A);
        
		mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, MCPWM_DUTY_MODE_1);
        mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, 50);
        mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_UNIT_0, MCPWM_OPR_A);
        mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_B, MCPWM_DUTY_MODE_1);
        mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_B, 50);
        mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_UNIT_1, MCPWM_OPR_A);
        prev_motors_state = 3;
        
    } else if (strcmp(kierunek, "stop") == 0) {
    	mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_UNIT_0, MCPWM_OPR_A);
    	mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_UNIT_0, MCPWM_OPR_B);
    	mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_UNIT_1, MCPWM_OPR_A);
    	mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_UNIT_1, MCPWM_OPR_B);
        prev_motors_state = 4;
    	
    } else if (strcmp(kierunek, "smooth_stop") == 0) {
    	switch (prev_motors_state)
    	{
			case 0: //PRZOD
				for(float i = 51; i>10 ; i-=11)
				{
					mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, MCPWM_DUTY_MODE_1);
			        mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, i-6);		//lewy
			        mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_UNIT_0, MCPWM_OPR_A);
					mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_A, MCPWM_DUTY_MODE_0);
			        mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_A, i+6);		//prawy
			        mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_UNIT_1, MCPWM_OPR_B);
			        vTaskDelay(50/portTICK_PERIOD_MS);
				}
				mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_UNIT_0, MCPWM_OPR_A);
		    	mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_UNIT_0, MCPWM_OPR_B);
		    	mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_UNIT_1, MCPWM_OPR_A);
		    	mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_UNIT_1, MCPWM_OPR_B);
			    vTaskDelay(50/portTICK_PERIOD_MS);
    		break;
    		case 1: //TYL
    			for(float i = 76; i>10 ; i-=12)
				{
					mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, MCPWM_DUTY_MODE_0);
			        mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, i+9);
			        mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_UNIT_0, MCPWM_OPR_B);
					mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_B, MCPWM_DUTY_MODE_1);
			        mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_B, i-9);
			        mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_UNIT_1, MCPWM_OPR_A);
			        vTaskDelay(50/portTICK_PERIOD_MS);
				}
				mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_UNIT_0, MCPWM_OPR_A);
		    	mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_UNIT_0, MCPWM_OPR_B);
		    	mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_UNIT_1, MCPWM_OPR_A);
		    	mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_UNIT_1, MCPWM_OPR_B);
			    vTaskDelay(50/portTICK_PERIOD_MS);
    		
    		break;
    		case 2: //LEWO
//    			int delay_modifier = 1;
//    			for(float i = 75-10; i>16 ; i-=20)
//				{
					mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, MCPWM_DUTY_MODE_0);
			        mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, 25);
			        mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_UNIT_0, MCPWM_OPR_B);
			        mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_A, MCPWM_DUTY_MODE_0);
			        mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_A, 25);
			        mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_UNIT_1, MCPWM_OPR_B);
			        vTaskDelay(400/portTICK_PERIOD_MS);
			        //delay_modifier++;
//				}
				mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_UNIT_0, MCPWM_OPR_A);
		    	mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_UNIT_0, MCPWM_OPR_B);
		    	mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_UNIT_1, MCPWM_OPR_A);
		    	mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_UNIT_1, MCPWM_OPR_B);
			    vTaskDelay(100/portTICK_PERIOD_MS);
    		
    		break;
    		case 3: //PRAWO
//    			int delay_modifier = 1;
//    			for(float i = 75-10; i>16 ; i-=10)
//				{
					mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, MCPWM_DUTY_MODE_1);
			        mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, 25);
			        mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_UNIT_0, MCPWM_OPR_A);
			        mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_B, MCPWM_DUTY_MODE_1);
			        mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_B, 25);
			        mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_UNIT_1, MCPWM_OPR_A);
			        vTaskDelay(600/portTICK_PERIOD_MS);
//			        vTaskDelay((delay_modifier*20)/portTICK_PERIOD_MS);
//			        delay_modifier++;
//				}
				mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_UNIT_0, MCPWM_OPR_A);
		    	mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_UNIT_0, MCPWM_OPR_B);
		    	mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_UNIT_1, MCPWM_OPR_A);
		    	mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_UNIT_1, MCPWM_OPR_B);
			    vTaskDelay(100/portTICK_PERIOD_MS);
    		break;
		}
    	
    }
}


int ble_gap_event_cb(struct ble_gap_event *event, void *arg) {
    switch (event->type) {
        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status == 0) {
                conn_handle_global = event->connect.conn_handle;
                ESP_LOGI(TAG, "Connected, handle %d", conn_handle_global);
            } else {
                ESP_LOGI(TAG, "Connection failed; status=%d", event->connect.status);
                adv_init();
            }
            break;

        case BLE_GAP_EVENT_DISCONNECT:
            ESP_LOGI(TAG, "Disconnected, reason=%d", event->disconnect.reason);
            if (conn_handle_global == event->disconnect.conn.conn_handle) {
                conn_handle_global = BLE_HS_CONN_HANDLE_NONE;
            }
            adv_init();
            break;

        case BLE_GAP_EVENT_SUBSCRIBE:
            ESP_LOGI(TAG, "Subscribe event: attr_handle=%d, reason=%d, prev=%d, cur=%d",
                event->subscribe.attr_handle,
                event->subscribe.reason,
                event->subscribe.prev_notify,
                event->subscribe.cur_notify);
            break;

        default:
            break;
    }
    return 0;
}

static int uart_tx_cpf_cb(uint16_t conn_handle, uint16_t attr_handle,
                struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    /*
     * This is the standard 7-byte data for the Characteristic Presentation Format Descriptor.
     * We are defining the format as a UTF-8 string.
     * Byte 0: Format (0x19 == UTF-8 string)
     * Byte 1: Exponent (0)
     * Bytes 2-3: Unit (0x2700 == unitless)
     * Byte 4: Namespace (1 == Bluetooth SIG)
     * Bytes 5-6: Description (0)
     */
    static const uint8_t cpf_data[] = { 0x19, 0x00, 0x00, 0x27, 0x01, 0x00, 0x00 };

    return os_mbuf_append(ctxt->om, cpf_data, sizeof(cpf_data));
}

static const struct ble_gatt_svc_def gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID128_DECLARE(/* ... */),
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                /* RX Characteristic (unchanged) */
                .uuid = BLE_UUID128_DECLARE(/* ... */),
                .access_cb = uart_rx_cb,
                .flags = BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_WRITE,
            },
            {
                /* TX Characteristic (MODIFIED) */
                .uuid = BLE_UUID128_DECLARE(/* ... */),
                .access_cb = uart_tx_cb,
                .val_handle = &tx_handle,
                .flags = BLE_GATT_CHR_F_NOTIFY,

                // --- This is the new part ---
                .descriptors = (struct ble_gatt_dsc_def[]) {
                    {
                        .uuid = BLE_UUID16_DECLARE(0x2904),
                        .att_flags = BLE_ATT_F_READ,
                        .access_cb = uart_tx_cpf_cb, 
                    },
                    {0} 
                }
            },
            {0} 
        },
    },
    {0} 
};


inline static void format_addr(char *addr_str, uint8_t addr[]) {
    sprintf(addr_str, "%02X:%02X:%02X:%02X:%02X:%02X", addr[0], addr[1],
            addr[2], addr[3], addr[4], addr[5]);
}

bool BTH_manual_control_used = 0;
bool BTH_do_it_one_time = 0;
char BTH_om_prev_state[6] = "";
char BTH_om_data_holder[6] = ""; 
static int uart_rx_cb(uint16_t conn_handle, uint16_t attr_handle,
                      struct ble_gatt_access_ctxt *ctxt, void *arg) 
{
    const struct os_mbuf *om = ctxt->om;
    char om_str[om->om_len + 1];
    memcpy(om_str, om->om_data, om->om_len);
    om_str[om->om_len] = '\0';
    if(strcmp(om_str, BTH_om_prev_state) != 0)
    {
		BTH_do_it_one_time = 0;
	}
	else if(BTH_do_it_one_time)
	{
		memcpy(om_str, BTH_om_prev_state, strlen(om_str));
	}
	else 
	{
		ESP_LOGE(TAG, "uart_rx_cb -> warunek strcmp(om_str, BTH_om_prev_state) NIE DZIALA");
	}
    
    if(strcmp(om_str, "start") == 0 && BTH_do_it_one_time != 1)
    {
		start_driving = 1;
		ble_uart_send((const unsigned char *)"Rozpoczecie jazdy", strlen("Rozpoczecie jazdy"));
		
		BTH_do_it_one_time = 1;
	}
    if(strcmp(om_str, "mc") == 0 && BTH_do_it_one_time != 1) //manual_control (wymagane włączenie tego do ręczego kierowania pojazdem)
    {
		BTH_manual_control_used = !BTH_manual_control_used;
		if (BTH_manual_control_used)
		{
			ble_uart_send((const unsigned char *)"Sterujesz pojazdem", strlen("Sterujesz pojazdem"));
		}
		else 
		{	
			ble_uart_send((const unsigned char *)"Nie sterujesz pojazdem", strlen("Nie sterujesz pojazdem"));
		}
		
		BTH_do_it_one_time = 1;
	}
    if(strcmp(om_str, "w") == 0 && BTH_manual_control_used)
    {
		sterowanie_silnikami("przod");
		ble_uart_send((const unsigned char *)"Jedzie do przodu", strlen("Jedzie do przodu"));
	}
	else if(strcmp(om_str, "s") == 0 && BTH_manual_control_used)
    {
		sterowanie_silnikami("tyl");
		ble_uart_send((const unsigned char *)"Jedzie do tylu", strlen("Jedzie do tylu"));
	}
	else if(strcmp(om_str, "a") == 0 && BTH_manual_control_used)
    {
		sterowanie_silnikami("lewo");
		ble_uart_send((const unsigned char *)"Skrecil w lewo", strlen("Skrecil w lewo"));
	}
	else if(strcmp(om_str, "d") == 0 && BTH_manual_control_used)
    {
		sterowanie_silnikami("prawo");
		ble_uart_send((const unsigned char *)"Skrecil w prawo", strlen("Skrecil w prawo"));
	}
	else if((strcmp(om_str, "ws") == 0 || strcmp(om_str, "stop") == 0 || strcmp(om_str, "x") == 0) && BTH_manual_control_used)
    {
		sterowanie_silnikami("stop");
		ble_uart_send((const unsigned char *)"Zatrzymal sie", strlen("Zatrzymal sie"));
		BTH_manual_control_used = 1;
	}
	else if(strcmp(om_str, "param") == 0 && BTH_do_it_one_time != 1)
    {	    	
    	int len = snprintf(NULL, 0, "Czas przejazdu: %02d:%02d\n", (int)(driving_time/60), (int)(driving_time%60));
		char* driving_time_str = malloc(len + 1);
		snprintf(driving_time_str, len+1, "Czas przejazdu: %02d:%02d\n", (int)(driving_time/60), (int)(driving_time%60));
		ble_uart_send((const unsigned char *)driving_time_str, len);
		
    	len = snprintf(NULL, 0, "Przemierzony dystans: %d.%d\n", (int)(travelled_distance), ((int)((travelled_distance)*10))%10);
		char* travelled_distance_str = malloc(len + 1);
		snprintf(travelled_distance_str, len+1, "Przemierzony dystans: %d.%d\n", (int)(travelled_distance), ((int)((travelled_distance)*10))%10);
		ble_uart_send((const unsigned char *)travelled_distance_str, len);
		
		len = snprintf(NULL, 0, "Zuzycie energii: %lu\n", Total_energy);
		char* Total_energy_str = malloc(len + 1);
		snprintf(Total_energy_str, len+1, "Zuzycie energii: %lu\n", Total_energy);
		ble_uart_send((const unsigned char *)Total_energy_str, len);
		
		free(driving_time_str);
		free(travelled_distance_str);
		free(Total_energy_str);
    	
		BTH_do_it_one_time = 1;      // jeśli to usuniesz to będzie się to wykonywało z każdym rozpoczęciem pętli app_main
	}
	
	if(!BTH_do_it_one_time)
	{
		memcpy(BTH_om_prev_state, om_str, strlen(om_str));
	}
	
    
    //ESP_LOGI(TAG, "Received from phone: %s", om_str);
    //ble_uart_send(om->om_data, om->om_len);
    return 0;
}


static int uart_tx_cb(uint16_t conn_handle, uint16_t attr_handle,
                      struct ble_gatt_access_ctxt *ctxt, void *arg) {
    return 0;
}

static void start_advertising(void) {
    struct ble_hs_adv_fields adv_fields = {0};
    struct ble_gap_adv_params adv_params = {0};
    const char *name = ble_svc_gap_device_name();
    int rc;

    adv_fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    adv_fields.tx_pwr_lvl_is_present = 1;
    adv_fields.name = (uint8_t *)name;
    adv_fields.name_len = strlen(name);
    adv_fields.name_is_complete = 1;

    rc = ble_gap_adv_set_fields(&adv_fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "set adv fields failed: %d", rc);
        return;
    }

    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;

    rc = ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER, &adv_params,
        ble_gap_event_cb, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "adv start failed: %d", rc);
        return;
    }

    ESP_LOGI(TAG, "Advertising started.");
}

void adv_init(void) {
    char addr_str[18];
    int rc;

    rc = ble_hs_util_ensure_addr(0);
    if (rc != 0) {
        ESP_LOGE(TAG, "no BT address!");
        return;
    }

    rc = ble_hs_id_infer_auto(0, &own_addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "address infer failed: %d", rc);
        return;
    }

    rc = ble_hs_id_copy_addr(own_addr_type, addr_val, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "address copy failed: %d", rc);
        return;
    }

    format_addr(addr_str, addr_val);
    ESP_LOGI(TAG, "Device address: %s", addr_str);

    start_advertising();
}

int gap_init(void) {
    int rc;

    ble_svc_gap_init();
    ble_svc_gatt_init();

    rc = ble_svc_gap_device_name_set(DEVICE_NAME);
    if (rc != 0) {
        ESP_LOGE(TAG, "device name set failed: %d", rc);
        return rc;
    }

    rc = ble_gatts_count_cfg(gatt_svcs);
    if (rc != 0) return rc;

    rc = ble_gatts_add_svcs(gatt_svcs);
    if (rc != 0) return rc;

    return 0;
}

void ble_uart_send(const uint8_t *data, size_t len) {
    if (conn_handle_global == BLE_HS_CONN_HANDLE_NONE) {
        ESP_LOGW(TAG, "No connection; cannot send.");
        return;
    }

    struct os_mbuf *om = ble_hs_mbuf_from_flat(data, len);
    if (!om) {
        ESP_LOGE(TAG, "Failed to allocate mbuf for send.");
        return;
    }

    int rc = ble_gattc_notify_custom(conn_handle_global, tx_handle, om);
    if (rc != 0) {
        ESP_LOGE(TAG, "Notify failed: %d", rc);
    }
}


static void on_stack_sync(void) {
    adv_init();
}

static void on_stack_reset(int reason) {
    ESP_LOGI(TAG, "nimble stack reset, reset reason: %d", reason);
}

static void nimble_host_config_init(void) {
    ble_hs_cfg.reset_cb = on_stack_reset;
    ble_hs_cfg.sync_cb = on_stack_sync;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;

    ble_gatts_count_cfg(gatt_svcs);
    ble_gatts_add_svcs(gatt_svcs);

    ble_store_config_init();
}

static void nimble_host_task(void *param) {
    ESP_LOGI(TAG, "nimble host task started");

    nimble_port_run();

    vTaskDelete(NULL);
}

//char mpc_result[38] = ""; // stara wersja łańcucha
char mpc_result1[26] = "";
char mpc_result2[21] = "";
void make_param_chain(time_t time, float distance, uint32_t energy)//przekonwertuj liczby na chary i pododawaj
{
	int start_number = 33; 
	int time_min = ((int)time)/60; //60 - max możliwa liczba
	int time_s = ((int)time)%60; //60
	int distance_int = distance; //5120
	int distance_quan = ((int)((distance)*10))%10; //5 //założyłem 0,5 cm ale to na oko
	int ener = energy; //9999 // nwm ile charów zajmie ta zmienna
	int control_number = time_min + time_s + distance_int + distance_quan + ener;
	int end_number = 55;
	//sprintf(mpc_result, "%d;%02d:%02d;%04d.%d;%04d;%05d;%d", start_number, time_min, time_s, distance_int, distance_quan, ener, control_number, end_number);
	sprintf(mpc_result1, "%d;%02d:%02d;%04d.%d;", start_number, time_min, time_s, distance_int, distance_quan);
	sprintf(mpc_result2, "%08d;%08d;%d", ener, control_number, end_number); // to 8 znaków dla energii jest tak na próbę
	
	printf("%s\n", mpc_result1); // wyświetlanie łacucha, żebyś widział aktualny wygląd łańcucha
	printf("%s\n", mpc_result2); 
	// ble_uart_send(&mpc_result1, strlen(mpc_result1)); // ta komeda (ble_uart_send) wysyła tylko 20 znaków przez co musiałem podzielić łańcuch na dwie części
	// ble_uart_send(&mpc_result2, strlen(mpc_result2)); 
}

void RTC_reset()
{
	struct timeval tv;
	tv.tv_sec = 0;
	tv.tv_usec = 0;
	settimeofday(&tv, NULL);
}

void app_main()
{
	// musiałem to zakomentować bo jak nie jest nic podłączone pod piny do i2c to cała konsola jest zawalona błędami
    TaskHandle_t I2C_Task_handle = NULL;
    xTaskCreatePinnedToCore(I2C_Task, "I2C Task", 4096, NULL, 1, &I2C_Task_handle, tskNO_AFFINITY);
    
	// Inicjalizacja adc dla czujnika halla	
    adc_oneshot_unit_handle_t adc1_handle;
    adc_oneshot_unit_init_cfg_t adc1_init_cfg = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE
    };
    adc_oneshot_new_unit(&adc1_init_cfg, &adc1_handle);
    adc_oneshot_chan_cfg_t adc_chan_cfg = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,       // domyślnie 12-bit
        .atten = ADC_ATTEN_DB_12                // pełny zakres (do ~3.3V)
    };
    adc_oneshot_config_channel(adc1_handle, HALL_ADC, &adc_chan_cfg); //hall
    adc_oneshot_config_channel(adc1_handle, ODB_KAT_ADC, &adc_chan_cfg); //kat
    // Deklaracja struktury z danymi dotyczącymi czujników ultradźwiękowych:
    Ultrasonic_data_t Ultrasonic_data = {0, {0, 0, 0, 0, 0}, {ECHO0, ECHO1, ECHO2, ECHO3, ECHO4}, {TRIGGER0, TRIGGER1, TRIGGER2, TRIGGER3, TRIGGER4}, NULL, NULL};

    // Konfiguracja licznika wywołującego pomiar czujnikiem ultradźwiękowym:
    gptimer_handle_t Periodic_timer = NULL;
    gptimer_config_t Periodic_timer_config = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000,
        .intr_priority = 0,
    };
    gptimer_new_timer(&Periodic_timer_config, &Periodic_timer);
    gptimer_alarm_config_t Periodic_timer_alarm_config = {
        .alarm_count = 50000,
        .reload_count = 0,
        .flags.auto_reload_on_alarm = true,
    };
    gptimer_event_callbacks_t Periodic_timer_callback = {
        .on_alarm = Periodic_handler,
    };
    gptimer_set_alarm_action(Periodic_timer, &Periodic_timer_alarm_config);
    gptimer_register_event_callbacks(Periodic_timer, &Periodic_timer_callback, &Ultrasonic_data);
    gptimer_enable(Periodic_timer);

    // Konfiguracja licznika sterującego pinem "trigger" czujnika ultradźwiękowego:
    gptimer_handle_t Oneshot_timer = NULL;
    gptimer_config_t Oneshot_timer_config = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000,
        .intr_priority = 0,
    };
    gptimer_new_timer(&Oneshot_timer_config, &Oneshot_timer);
    gptimer_alarm_config_t Oneshot_timer_alarm_config = {
        .alarm_count = 1000,
        .reload_count = 0,
        .flags.auto_reload_on_alarm = false,
    };
    gptimer_event_callbacks_t Oneshot_timer_callback = {
        .on_alarm = Oneshot_handler,
    };
    gptimer_set_alarm_action(Oneshot_timer, &Oneshot_timer_alarm_config);
    gptimer_register_event_callbacks(Oneshot_timer, &Oneshot_timer_callback, &Ultrasonic_data);
    gptimer_enable(Oneshot_timer);
    
    Ultrasonic_data.Trigger_timer = Oneshot_timer;
    Ultrasonic_data.Ultrasonic_timer = Periodic_timer;

    gpio_config_t IO_config = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = OUTPUT_PINS,
        .pull_down_en = 0,
        .pull_up_en = 0,
    };
    gpio_config(&IO_config);

    IO_config.intr_type = GPIO_INTR_ANYEDGE;
    IO_config.pin_bit_mask = INPUT_PINS;
    IO_config.mode = GPIO_MODE_INPUT;
    gpio_config(&IO_config);

        // Konfiguracja filtrów wejść "echo":
        gpio_pin_glitch_filter_config_t Filter_config = {
            .clk_src = GLITCH_FILTER_CLK_SRC_DEFAULT,
        };
        gpio_glitch_filter_handle_t Filters_array[5] = {NULL, NULL, NULL, NULL, NULL};
        for(uint32_t i = 0; i < 5; i++)
        {
            Filter_config.gpio_num = Ultrasonic_data.Echo_pins[i];
            gpio_new_pin_glitch_filter(&Filter_config, &Filters_array[i]);
            gpio_glitch_filter_enable(Filters_array[i]);
        }
    
        // Dołączanie przerwań do pinów "echo":
        gpio_install_isr_service(0);
        for(uint32_t i = 0; i < 5; i++)
        {
            gpio_isr_handler_add(Ultrasonic_data.Echo_pins[i], IO_Handler, &Ultrasonic_data);
        }
    
        // Uruchomienie licznika wywołującego pomiar czujnikiem ultradźwiękowym:
        gptimer_start(Periodic_timer);
        
        // inicjalizacja silników
        mcpwm_init_mostek_h();
        
        // czujnik szczelinowy pcnt - init
	    pcnt_unit_config_t unit_config = {
	        .high_limit = PCNT_HIGH_LIMIT,
	        .low_limit = PCNT_LOW_LIMIT,
	    };
	    
	    pcnt_new_unit(&unit_config, &pcnt_unit);
	
	    pcnt_glitch_filter_config_t filter_config = {
	        .max_glitch_ns = 1000,
	    };
	    pcnt_unit_set_glitch_filter(pcnt_unit, &filter_config);
	
	    // init - inicjalizacja pinów
	    pcnt_chan_config_t chan_a_config = {
	        .edge_gpio_num = SZCZEL_GPIO,
	        .level_gpio_num = -1,
	    };
	    pcnt_channel_handle_t pcnt_chan_a = NULL;
	    pcnt_new_channel(pcnt_unit, &chan_a_config, &pcnt_chan_a);
	
	    // ustawienie reakcji na dane zbocze (aktualnie - zbocze opadające - inkrementacja i zbocze narastające - nic)
	    pcnt_channel_set_edge_action(pcnt_chan_a, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_LEVEL_ACTION_KEEP);
	
	    // tworzenie kolejki i przerwania
	    pcnt_unit_enable(pcnt_unit);
	    pcnt_unit_clear_count(pcnt_unit);
	    pcnt_unit_start(pcnt_unit);
    
    	int szczel_state;
        int szczel_range_event;
        
        //bth-ble init
        esp_err_t ret = nvs_flash_init();

	    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
	        ESP_ERROR_CHECK(nvs_flash_erase());
	        ret = nvs_flash_init();
	    }
	    if (ret != ESP_OK) {
	        ESP_LOGE(TAG, "failed to init NVS flash, code: %d", ret);
	        return;
	    }
	
	    ret = nimble_port_init();
	    if (ret != ESP_OK) {
	        ESP_LOGE(TAG, "failed to init NimBLE stack, code: %d", ret);
	        return;
	    }
	
	    int rc = gap_init();
	    if (rc != 0) {
	        ESP_LOGE(TAG, "failed to init GAP service, code: %d", rc);
	        return;
	    }
	
	    nimble_host_config_init();
	
	    xTaskCreate(nimble_host_task, "nimble_host", 4 * 1024, NULL, 5, NULL);
        
        double trasa = funkcja_trasy(kat_do_mety);
        while(start_driving == 0){
            vTaskDelay(1000/portTICK_PERIOD_MS);
        };
        int readings;
        int offset = 0;

        for(int i = 0; i<10; i++){
            adc_oneshot_read(adc1_handle, HALL_ADC, &readings);
            offset += readings;
            vTaskDelay(100/portTICK_PERIOD_MS);
        }
        offset = offset/10;
        ble_uart_send((unsigned char*) &offset, sizeof((unsigned char*) &offset));


        int obroty_hall = 0;
        int hall_adc_reading = 0;
        static int hall_readings[HALL_SAMPLE_COUNT] = {0};
        static int hall_readings_sorted[HALL_SAMPLE_COUNT] = {0};
        static int hall_index = 0;
        static int hall_median = 0;
        static int hall_detections = 0;

        bool na_planszy = true;
        bool przejscie = false;
        signed int tickCount2;
        int send_cnt = 100;
        signed int start_przod = 0;
        signed int stop_przod;
        signed int roznica;
        bool skret = false;
        float obrot_przed_skret = 0.0;
        Point poprzednia_pozycja;
        int hall_state = 0;
        int odb_kat_adc_reading = 0;
        //bool odb_kat_state = 0;
        bool jazda_do_granicy = false;
        bool zygzak_start = true;
        bool zygzak_waitfor_hall = false;
        bool zygzak_waitfor_hall_start = true;
        int pseudotimer = 0;
        //long long hall_offset;
        int turns_left_num = 0;
        while(1)
        {	
            

            
//            if(hall_state_cnt >= 10)// || odb_kat_adc_reading < ODB_THRESHOLD)
//                {
//                    sterowanie_silnikami("stop");
//                    break;
//                }

//			printf("hall: %d\n", hall_adc_reading);
//			vTaskDelay(500 / portTICK_PERIOD_MS);

//			if(send_cnt>=1000){
//                int len = snprintf(NULL, 0, "X: %.2f\n", pozycja.x);
//                char* ble_string = malloc(len + 1);
//                snprintf(ble_string, len+1, "X: %.2f\n", pozycja.x);
//                ble_uart_send((const unsigned char *)ble_string, len);
//                
//                len = snprintf(NULL, 0, "Y: %.2f\n", pozycja.y);
//                char* ble_string_2 = malloc(len + 1);
//                snprintf(ble_string_2, len+1, "Y: %.2f\n", pozycja.y);
//                ble_uart_send((const unsigned char *)ble_string_2, len);
//                
//                len = snprintf(NULL, 0, "hall: %d\n", hall_state);
//                char* hall_ble_string = malloc(len + 1);
//                snprintf(hall_ble_string, len+1, "hall: %d\n", hall_state);
//                ble_uart_send((const unsigned char *)hall_ble_string, len);
//                
//                free(ble_string);
//                free(ble_string_2);
//                free(hall_ble_string);
//                
//                send_cnt = 0;
//            }
//            send_cnt++;



            if(start){
                    tick_start = kat_do_mety/6;
                    obecny_obrot = kat_do_mety;
                    pcnt_unit_get_count(pcnt_unit, &tickCount);
                    pcnt_unit_get_count(pcnt_unit, &tickCount2);
                    while((tickCount2 - tickCount) < tick_start) {
                        sterowanie_silnikami("lewo");
                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
                    }
                    sterowanie_silnikami("stop");
                    vTaskDelay(250/portTICK_PERIOD_MS);
                    start = false;
                    akcja = PROSTO;
                    turns_left_num = 0;
            }
//            akcja = PROSTO;

        //     sterowanie_silnikami("stop");
        //    int hall_adc_reading = 0;
        //     adc_oneshot_read(adc1_handle, HALL_ADC, &hall_adc_reading);
        //     hall_adc_reading -= offset;

        //     //hall_sum -= hall_readings[hall_index];
        //     hall_readings[hall_index] = hall_adc_reading;
        //     //hall_sum += hall_adc_reading;
        //     hall_index = (hall_index + 1) % HALL_SAMPLE_COUNT;
            
        //     for(int i =0; i<HALL_SAMPLE_COUNT; i++){
        //         hall_readings_sorted[i] = hall_readings[i];
        //     }

        //    qsort(hall_readings_sorted, HALL_SAMPLE_COUNT, sizeof(int), compare);
        //     hall_median = hall_readings_sorted[HALL_SAMPLE_COUNT/2];
        //     printf("HALL: %d", hall_median);
        //     vTaskDelay(100/portTICK_PERIOD_MS);




            switch(akcja){
                case OMIJANIE_LEWO:                
                    if(start_omijania){
                        poprzednia_pozycja = pozycja;
                        start_omijania = false;
                    }

                    odb_kat_adc_reading = 0;
                    adc_oneshot_read(adc1_handle, ODB_KAT_ADC, &odb_kat_adc_reading);
                    if(odb_kat_adc_reading < ODB_THRESHOLD && na_planszy){
                        sterowanie_silnikami("stop");
                        vTaskDelay(500/portTICK_PERIOD_MS);
                        if(turns_left_num > 2 && Ultrasonic_data.Distance[0]/58>=50){
                            start_omijania = true;
                            akcja = AWARYJNY_START;
                            break;
                        }
                        pcnt_unit_get_count(pcnt_unit, &tickCount);
                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
                        usuwanie_tickow_skret(&roznica, start_przod);
                        obrot_przed_skret = obecny_obrot;
                        skret = true;
                        while(tickCount2 - tickCount < RIGHT_180DEG){
                            sterowanie_silnikami("prawo");
                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
                        }
                        obecny_obrot -= 180;
                        sterowanie_silnikami("stop");
                        vTaskDelay(500/portTICK_PERIOD_MS);
                        akcja = OMIJANIE_PRAWO;
                        start_omijania = true;
                        break;
                    }

                    sterowanie_silnikami("przod");
                    
                    // if(Ultrasonic_data.Distance[0]/58<50){
                    //     przeszkoda_z_lewej = true;
                    // }
                    
                    if(turns_left_num < 3)
                    {
//						if(Ultrasonic_data.Distance[0]/58 < 50){przeszkoda_z_lewej = true;}
						if(Ultrasonic_data.Distance[0]/58>=50 && (przeszkoda_z_lewej || przeszkoda_z_lewej_ii)){
	                        vTaskDelay(200/portTICK_PERIOD_MS);
	                        if(Ultrasonic_data.Distance[0]/58>=50){
	                            sterowanie_silnikami("stop");
	                            vTaskDelay(500/portTICK_PERIOD_MS);
	                            usuwanie_tickow_skret(&roznica, start_przod);
	                            obrot_przed_skret = obecny_obrot;
	                            skret = true;
	                            pcnt_unit_get_count(pcnt_unit, &tickCount);
	                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
	                            while(tickCount2-tickCount<LEFT_90DEG+3){
	                                sterowanie_silnikami("lewo");
	                                pcnt_unit_get_count(pcnt_unit, &tickCount2);
	                            }
	                            obecny_obrot += 90;
	                            sterowanie_silnikami("stop");
	                            vTaskDelay(500/portTICK_PERIOD_MS);
	                            przeszkoda_z_lewej = false;
	                            przeszkoda_z_lewej_ii = false;
	                            
	                            turns_left_num++;
	                        }
                        
                    	}
					}
                    
                    for(int i = 1; i < 4; i++){
                        if(Ultrasonic_data.Distance[i]/58 <= 20){
                            sterowanie_silnikami("stop");
                            vTaskDelay(500/portTICK_PERIOD_MS);
                            usuwanie_tickow_skret(&roznica, start_przod);
							obrot_przed_skret = obecny_obrot;
							skret = true;
                            pcnt_unit_get_count(pcnt_unit, &tickCount);
                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
                            while(tickCount2 - tickCount < RIGHT_90DEG){
                                sterowanie_silnikami("prawo");
                                pcnt_unit_get_count(pcnt_unit, &tickCount2);
                            }
                            obecny_obrot -=90;
                            sterowanie_silnikami("stop");
                            vTaskDelay(500/portTICK_PERIOD_MS);
                            //przeszkoda_z_lewej = true;
                            
                            turns_left_num--;
                            
                            if(turns_left_num<-1)
                            {
								przeszkoda_z_lewej_ii = true;
							}
							else
							{
								przeszkoda_z_lewej_ii = false;
							}
                        }
                    }
                    
                    if(Ultrasonic_data.Distance[0]/58 <= 10)
                    {
						//prawo 90st
						//przod np. 100ms
						//lewo 90st
						
						// skręt w prawo o 90 st
						sterowanie_silnikami("stop");
	                    vTaskDelay(200/portTICK_PERIOD_MS);
						usuwanie_tickow_skret(&roznica, start_przod);
						obrot_przed_skret = obecny_obrot;
						skret = true;
	                    tick_start = 21;
	                    pcnt_unit_get_count(pcnt_unit, &tickCount);
	                    pcnt_unit_get_count(pcnt_unit, &tickCount2);
	                    while((tickCount2 - tickCount) < tick_start) {
							//printf("2\n");
	                        sterowanie_silnikami("prawo");
	                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
	                    }
	                    przejscie = false;
	                    sterowanie_silnikami("stop");
	                    obecny_obrot = obecny_obrot - 90;
	                    vTaskDelay(200/portTICK_PERIOD_MS);
	                    
	                    for(int i = 1; i<4; i++){
                            if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
                                sterowanie_silnikami("stop");
                    			vTaskDelay(250/portTICK_PERIOD_MS);
                                przejscie = true;
                                break;
                            }
                        }
                        if(przejscie){break;}
	                    
						// jazda prosto przez 200 ms
	                    sterowanie_silnikami("przod");
	                    vTaskDelay(200/portTICK_PERIOD_MS);
	                    
	                    for(int i = 1; i<4; i++){
                            if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
                                sterowanie_silnikami("stop");
                    			vTaskDelay(250/portTICK_PERIOD_MS);
                                przejscie = true;
                                break;
                            }
                        }
                        if(przejscie){break;}
	                    
						// skręt w lewo 90 st
                        sterowanie_silnikami("stop");
                    	vTaskDelay(200/portTICK_PERIOD_MS);
						usuwanie_tickow_skret(&roznica, start_przod);
						obrot_przed_skret = obecny_obrot;
						skret = true;
	                    tick_start = 21;
	                    pcnt_unit_get_count(pcnt_unit, &tickCount);
	                    pcnt_unit_get_count(pcnt_unit, &tickCount2);
	                    while((tickCount2 - tickCount) < tick_start) {
							//printf("2\n");
	                        sterowanie_silnikami("lewo");
	                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
	                    }
	                    przejscie = false;
	                    sterowanie_silnikami("stop");
	                    obecny_obrot = obecny_obrot + 90;
	                    vTaskDelay(200/portTICK_PERIOD_MS);
					}
	                    przejscie = false;

                    if(pozycja.y-15<(trasa*pozycja.x) && pozycja.y+15>(trasa*pozycja.x) && (sqrt(pozycja.x*pozycja.x + pozycja.y*pozycja.y)-sqrt(poprzednia_pozycja.x*poprzednia_pozycja.x + poprzednia_pozycja.y*poprzednia_pozycja.y))>1){
                        sterowanie_silnikami("stop");
                        vTaskDelay(500/portTICK_PERIOD_MS);
                        usuwanie_tickow_skret(&roznica, start_przod);
                        obrot_przed_skret = obecny_obrot;
                        skret = true;
                        pcnt_unit_get_count(pcnt_unit, &tickCount);
                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
                        if(obecny_obrot > kat_do_mety){
                            while(tickCount2-tickCount < RIGHT_90DEG){
                                sterowanie_silnikami("prawo");
                                pcnt_unit_get_count(pcnt_unit, &tickCount2);
                            }
                            obecny_obrot -=90;
                        } else {
                            while(tickCount2-tickCount < LEFT_90DEG){
                                sterowanie_silnikami("lewo");
                                pcnt_unit_get_count(pcnt_unit, &tickCount2);
                            }
                            obecny_obrot += 90;
                        }
                        sterowanie_silnikami("stop");
                        vTaskDelay(500/portTICK_PERIOD_MS);
                        start_omijania = true;
                        akcja = PROSTO;
                        turns_left_num = 0;
                    }

                    break;
                case STOP:
                    sterowanie_silnikami("stop");
                    break;
                case OMIJANIE_PRAWO:
                    if (!(odb_kat_adc_reading < ODB_THRESHOLD))
                    {
                    	sterowanie_silnikami("przod");
					}                 
                    odb_kat_adc_reading = 0;
				    adc_oneshot_read(adc1_handle, ODB_KAT_ADC, &odb_kat_adc_reading);			            
		            //printf("%d\n", odb_kat_adc_reading);

                    
                    if(odb_kat_adc_reading < ODB_THRESHOLD && na_planszy)
                    {
                        sterowanie_silnikami("stop");
                        vTaskDelay(250/portTICK_PERIOD_MS);
                        if(turns_left_num > 2 && Ultrasonic_data.Distance[4]/58>=50){
                            start_omijania = true;
                            akcja = AWARYJNY_START;
                            break;
                        }
                        usuwanie_tickow_skret(&roznica, start_przod);
                        obrot_przed_skret = obecny_obrot;
                        skret = true;          
                        tick_start = 38;
                        pcnt_unit_get_count(pcnt_unit, &tickCount);
                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
                        while((tickCount2 - tickCount) < tick_start) {
                            sterowanie_silnikami("prawo");
                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
                        }
                        sterowanie_silnikami("stop");
                        vTaskDelay(1000/portTICK_PERIOD_MS);
                        //akcja = STOP;
                        obecny_obrot = obecny_obrot - 180;
                        akcja = OMIJANIE_LEWO;
                            
                        na_planszy = false;
	    				break;
                    }
                    
                    if(turns_left_num < 3)
                    {
//	                    if(Ultrasonic_data.Distance[4]/58 < 50){przeszkoda_z_lewej = true;}
	                    if(Ultrasonic_data.Distance[4]/58 >= 50 && (przeszkoda_z_lewej || przeszkoda_z_lewej_ii)){
	                        przeszkoda_z_lewej = false;
	                        przeszkoda_z_lewej_ii = false;
	                        na_planszy = true;
	                        sterowanie_silnikami("stop");    
	                        usuwanie_tickow_skret(&roznica, start_przod);
							obrot_przed_skret = obecny_obrot;
							skret = true;
	                        tick_start = 21;
	                        pcnt_unit_get_count(pcnt_unit, &tickCount);
	                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
	                        while((tickCount2 - tickCount) < tick_start) {
	                            sterowanie_silnikami("prawo");
	                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
	                        }
	                        sterowanie_silnikami("stop");
	                        vTaskDelay(1000/portTICK_PERIOD_MS);
	                        //akcja = STOP;
	                        obecny_obrot = obecny_obrot - 90;
	                            
	                        turns_left_num++;
	                    }
                    }
                    for(int i = 1; i<4; i++){
                        if(Ultrasonic_data.Distance[i]/58 <= 10){
                            sterowanie_silnikami("stop");
                            na_planszy = true;
                            usuwanie_tickow_skret(&roznica, start_przod);
							obrot_przed_skret = obecny_obrot;
							skret = true;              
                            tick_start = 21;
                            pcnt_unit_get_count(pcnt_unit, &tickCount);
                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
                            while((tickCount2 - tickCount) < tick_start) {
                                sterowanie_silnikami("lewo");
                                pcnt_unit_get_count(pcnt_unit, &tickCount2);
                            }
                            sterowanie_silnikami("stop");
                            vTaskDelay(1000/portTICK_PERIOD_MS);
                            //akcja = STOP;
                            obecny_obrot = obecny_obrot + 90;
                            
                            turns_left_num--;
                            
                            if(turns_left_num<-1)
                            {
								przeszkoda_z_lewej_ii = true;
							}
							else
							{
								przeszkoda_z_lewej_ii = false;
							}
                        }
                    }
                    
                    if(Ultrasonic_data.Distance[4]/58 <= 10)
                    {						
						
						// skręt w lewo o 90 st
						sterowanie_silnikami("stop");
	                    vTaskDelay(200/portTICK_PERIOD_MS);
						usuwanie_tickow_skret(&roznica, start_przod);
						obrot_przed_skret = obecny_obrot;
						skret = true;
	                    tick_start = 21;
	                    pcnt_unit_get_count(pcnt_unit, &tickCount);
	                    pcnt_unit_get_count(pcnt_unit, &tickCount2);
	                    while((tickCount2 - tickCount) < tick_start) {
							//printf("2\n");
	                        sterowanie_silnikami("lewo");
	                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
	                    }
	                    przejscie = false;
	                    sterowanie_silnikami("stop");
	                    obecny_obrot = obecny_obrot + 90;
	                    vTaskDelay(200/portTICK_PERIOD_MS);
	                    
	                    for(int i = 1; i<4; i++){
                            if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
                                sterowanie_silnikami("stop");
                    			vTaskDelay(250/portTICK_PERIOD_MS);
                                przejscie = true;
                                break;
                            }
                        }
                        if(przejscie){break;}
	                    
						// jazda prosto przez 200 ms
	                    sterowanie_silnikami("przod");
	                    vTaskDelay(200/portTICK_PERIOD_MS);
	                    
	                    for(int i = 1; i<4; i++){
                            if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
                                sterowanie_silnikami("stop");
                    			vTaskDelay(250/portTICK_PERIOD_MS);
                                przejscie = true;
                                break;
                            }
                        }
                        if(przejscie){break;}
	                    
						// skręt w prawo 90 st
                        sterowanie_silnikami("stop");
                    	vTaskDelay(200/portTICK_PERIOD_MS);
						usuwanie_tickow_skret(&roznica, start_przod);
						obrot_przed_skret = obecny_obrot;
						skret = true;
	                    tick_start = 21;
	                    pcnt_unit_get_count(pcnt_unit, &tickCount);
	                    pcnt_unit_get_count(pcnt_unit, &tickCount2);
	                    while((tickCount2 - tickCount) < tick_start) {
							//printf("2\n");
	                        sterowanie_silnikami("prawo");
	                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
	                    }
	                    przejscie = false;
	                    sterowanie_silnikami("stop");
	                    obecny_obrot = obecny_obrot - 90;
	                    vTaskDelay(200/portTICK_PERIOD_MS);
					}
	                    przejscie = false;
                    
                   if(pozycja.y-10<(trasa*pozycja.x) && pozycja.y+10>(trasa*pozycja.x) && (sqrt(pozycja.x*pozycja.x + pozycja.y*pozycja.y)-sqrt(poprzednia_pozycja.x*poprzednia_pozycja.x + poprzednia_pozycja.y*poprzednia_pozycja.y))>2){
                       na_planszy = true;
                        usuwanie_tickow_skret(&roznica, start_przod);
						obrot_przed_skret = obecny_obrot;
						skret = true;
                       sterowanie_silnikami("stop");
                       vTaskDelay(200/portTICK_PERIOD_MS);
                       if(obecny_obrot > kat_do_mety){
                           tick_start = 15;
                           pcnt_unit_get_count(pcnt_unit, &tickCount);
                           pcnt_unit_get_count(pcnt_unit, &tickCount2);
                           while((tickCount2 - tickCount) < tick_start) {
                               sterowanie_silnikami("prawo");
                               pcnt_unit_get_count(pcnt_unit, &tickCount2);
                           }
                           sterowanie_silnikami("stop");
                       		vTaskDelay(200/portTICK_PERIOD_MS);
                       } else if (obecny_obrot < kat_do_mety) {
                           tick_start = 21;
                           pcnt_unit_get_count(pcnt_unit, &tickCount);
                           pcnt_unit_get_count(pcnt_unit, &tickCount2);
                           while((tickCount2 - tickCount) < tick_start) {
                               sterowanie_silnikami("lewo");
                               pcnt_unit_get_count(pcnt_unit, &tickCount2);
                           }
                           sterowanie_silnikami("stop"); 
                       		vTaskDelay(200/portTICK_PERIOD_MS);
                       }
                       obecny_obrot = kat_do_mety;
                       akcja = PROSTO;
                       turns_left_num = 0;
                   }
                    break;
                case PROSTO:
//                	double distance_cm[5];
//		            for(uint8_t i = 0; i < NUMBER_OF_SENSORS; ++i) 
//		            {
//		        		distance_cm[i] = Ultrasonic_data.Distance[i] / 58.0;
//		        	}
//		
//		            printf("========================\n");
////		            printf("Czujnik ultra 0: %f cm\n", distance_cm[0]);
////		            printf("Czujnik ultra 4: %f cm\n", distance_cm[4]);
//		            for(uint8_t i = 0; i < NUMBER_OF_SENSORS; ++i) 
//		            {
//		            	printf("Czujnik ultra %d: %f cm\n", i, distance_cm[i]);
//		        	}
//		        	vTaskDelay(330/portTICK_PERIOD_MS);

					
                    sterowanie_silnikami("przod");
                    pcnt_unit_get_count(pcnt_unit, &start_przod);
                    
                    
                    przesz_po_lewej = 0;
                    przesz_po_prawej = 0;
                    int dzony = 0;
                    przejscie = 0;
                    			
//                    			if(Ultrasonic_data.Distance[0]/58.0 > 10.0)
//		                        {
//	                    			sterowanie_silnikami("stop");
//		                        	vTaskDelay(200/portTICK_PERIOD_MS);
//			                        usuwanie_tickow_skret(&roznica, start_przod);
//			                        obrot_przed_skret = obecny_obrot;
//			                        skret = true;          
//			                        tick_start = 12;
//			                        pcnt_unit_get_count(pcnt_unit, &tickCount);
//			                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
//			                        while((tickCount2 - tickCount) < tick_start) {
//			                            sterowanie_silnikami("lewo");
//			                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
//			                        }
////			                        sterowanie_silnikami("stop");
////			                        vTaskDelay(200/portTICK_PERIOD_MS);
//			                        
//			                        sterowanie_silnikami("stop");
//		                        	vTaskDelay(200/portTICK_PERIOD_MS);
//			                        usuwanie_tickow_skret(&roznica, start_przod);
//			                        obrot_przed_skret = obecny_obrot;
//			                        skret = true;          
//			                        tick_start = 11;
//			                        pcnt_unit_get_count(pcnt_unit, &tickCount);
//			                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
//			                        while((tickCount2 - tickCount) < tick_start) {
//			                            sterowanie_silnikami("prawo");
//			                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
//			                        }
//			                        sterowanie_silnikami("stop");
//			                        vTaskDelay(200/portTICK_PERIOD_MS);
//	//			                    obecny_obrot = obecny_obrot - 45;
//								}
//
//								if(Ultrasonic_data.Distance[0]/58.0 > 10.0)
//		                        {
//		                       		sterowanie_silnikami("stop");
//		                        	vTaskDelay(200/portTICK_PERIOD_MS);
//			                        usuwanie_tickow_skret(&roznica, start_przod);
//			                        obrot_przed_skret = obecny_obrot;
//			                        skret = true;          
//			                        tick_start = 11; //20
//			                        pcnt_unit_get_count(pcnt_unit, &tickCount);
//			                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
//			                        while((tickCount2 - tickCount) < tick_start) {
//			                            sterowanie_silnikami("prawo");
//			                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
//			                        }
////			                        sterowanie_silnikami("stop");
////			                        vTaskDelay(200/portTICK_PERIOD_MS);
//	//			                    obecny_obrot = obecny_obrot - 45;
//	
//									sterowanie_silnikami("stop");
//		                        	vTaskDelay(200/portTICK_PERIOD_MS);
//			                        usuwanie_tickow_skret(&roznica, start_przod);
//			                        obrot_przed_skret = obecny_obrot;
//			                        skret = true;          
//			                        tick_start = 11;
//			                        pcnt_unit_get_count(pcnt_unit, &tickCount);
//			                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
//			                        while((tickCount2 - tickCount) < tick_start) {
//			                            sterowanie_silnikami("lewo");
//			                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
//			                        }
//			                        sterowanie_silnikami("stop");
//			                        vTaskDelay(200/portTICK_PERIOD_MS);
//								}
                    
                    while (!przejscie){
						
						sterowanie_silnikami("przod");
//	                    vTaskDelay(500/portTICK_PERIOD_MS);
						
//		                odb_kat_adc_reading = 0;
//			            adc_oneshot_read(adc1_handle, ODB_KAT_ADC, &odb_kat_adc_reading);
//                        if(odb_kat_adc_reading < ODB_THRESHOLD){przejscie = true;}			            
//			            printf("%d\n", odb_kat_adc_reading);
//////			            vTaskDelay(250/portTICK_PERIOD_MS);

                        
//                            if(Ultrasonic_data.Distance[0]/58.0 < 25.0 && Ultrasonic_data.Distance[1]/58.0 < 30.0){
//                                sterowanie_silnikami("stop");
//                    			vTaskDelay(250/portTICK_PERIOD_MS);
//                                przejscie = true;
//                                przesz_po_lewej = 1;
//                            }
//                        
//                            if(Ultrasonic_data.Distance[4]/58.0 < 25.0 && Ultrasonic_data.Distance[3]/58.0 < 30.0){
//                                sterowanie_silnikami("stop");
//                    			vTaskDelay(250/portTICK_PERIOD_MS);
//                                przejscie = true;
//	                            przesz_po_prawej = 1;
//                            }
                            
//                            if(przeszkoda_na_rogu[0] && przeszkoda_na_rogu[1] && przeszkoda_na_rogu[2] && !przeszkoda_na_rogu[4]){
//                                sterowanie_silnikami("stop");
//                    			vTaskDelay(250/portTICK_PERIOD_MS);
//                                przejscie = true;
//                                przesz_po_lewej = 1;
//                            }
//                        
//                            if(!przeszkoda_na_rogu[0] && przeszkoda_na_rogu[2] && przeszkoda_na_rogu[3] && przeszkoda_na_rogu[4]){
//                                sterowanie_silnikami("stop");
//                    			vTaskDelay(250/portTICK_PERIOD_MS);
//                                przejscie = true;
//	                            przesz_po_prawej = 1;
//                            }
//							if(time(NULL) - dzony > 0)
//							{
								//skret w lewo o 45 st
//								sterowanie_silnikami("stop");
//	                        	vTaskDelay(200/portTICK_PERIOD_MS);
//		                        usuwanie_tickow_skret(&roznica, start_przod);
//		                        obrot_przed_skret = obecny_obrot;
//		                        skret = true;          
//		                        tick_start = 12;
//		                        pcnt_unit_get_count(pcnt_unit, &tickCount);
//		                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
//		                        while((tickCount2 - tickCount) < tick_start) {
//		                            sterowanie_silnikami("lewo");
//		                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
//		                        }
//		                        sterowanie_silnikami("stop");
//		                        vTaskDelay(200/portTICK_PERIOD_MS);
////			                    obecny_obrot = obecny_obrot + 45;
//			                    
//			                    for(int i = 1; i<4; i++){
//		                            if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
//										przejscie = true;
//		                                break;
//		                            }
//		                        }
//		                        if(przejscie){break;}
//			                    
//			                    //skret w prawo o 90 st
//			                    sterowanie_silnikami("stop");
//	                        	vTaskDelay(200/portTICK_PERIOD_MS);
//		                        usuwanie_tickow_skret(&roznica, start_przod);
//		                        obrot_przed_skret = obecny_obrot;
//		                        skret = true;          
//		                        tick_start = 20;
//		                        pcnt_unit_get_count(pcnt_unit, &tickCount);
//		                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
//		                        while((tickCount2 - tickCount) < tick_start) {
//		                            sterowanie_silnikami("prawo");
//		                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
//		                        }
//		                        sterowanie_silnikami("stop");
//		                        vTaskDelay(200/portTICK_PERIOD_MS);
////			                    obecny_obrot = obecny_obrot - 90;
//			                    
//			                    for(int i = 1; i<4; i++){
//		                            if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
//										przejscie = true;
//		                                break;
//		                            }
//		                        }
//		                        if(przejscie){break;}
//			                    
//			                    //skret w lewo o 45 st
//								sterowanie_silnikami("stop");
//	                        	vTaskDelay(200/portTICK_PERIOD_MS);
//		                        usuwanie_tickow_skret(&roznica, start_przod);
//		                        obrot_przed_skret = obecny_obrot;
//		                        skret = true;          
//		                        tick_start = 9;
//		                        pcnt_unit_get_count(pcnt_unit, &tickCount);
//		                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
//		                        while((tickCount2 - tickCount) < tick_start) {
//		                            sterowanie_silnikami("lewo");
//		                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
//		                        }
//		                        sterowanie_silnikami("stop");
//		                        vTaskDelay(200/portTICK_PERIOD_MS);
////			                    obecny_obrot = obecny_obrot + 45;
//			                    
//			                    for(int i = 1; i<4; i++){
//		                            if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
//										przejscie = true;
//		                                break;
//		                            }
//		                        }
		                        
		                        
		                        if((Ultrasonic_data.Distance[0]/58 <= 15) && (Ultrasonic_data.Distance[4]/58 > 30))
			                    {
									//prawo 90st
									//przod np. 100ms
									//lewo 90st
									
									// skręt w prawo o 90 st
									usuwanie_tickow_skret(&roznica, start_przod);
									obrot_przed_skret = obecny_obrot;
									skret = true;
				                    tick_start = 21;
				                    pcnt_unit_get_count(pcnt_unit, &tickCount);
				                    pcnt_unit_get_count(pcnt_unit, &tickCount2);
				                    while((tickCount2 - tickCount) < tick_start) {
										//printf("2\n");
				                        sterowanie_silnikami("prawo");
				                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
				                    }
				                    przejscie = false;
				                    sterowanie_silnikami("stop");
//				                    obecny_obrot = obecny_obrot - 90;
				                    vTaskDelay(200/portTICK_PERIOD_MS);
				                    
//				                    for(int i = 1; i<4; i++){
//			                            if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
//			                                sterowanie_silnikami("stop");
//			                    			vTaskDelay(250/portTICK_PERIOD_MS);
//			                                przejscie = true;
//			                                break;
//			                            }
//			                        }
				                    
									// jazda prosto przez 200 ms
				                    sterowanie_silnikami("przod");
				                    vTaskDelay(200/portTICK_PERIOD_MS);
				                    
//				                    for(int i = 1; i<4; i++){
//			                            if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
//			                                sterowanie_silnikami("stop");
//			                    			vTaskDelay(250/portTICK_PERIOD_MS);
//			                                przejscie = true;
//			                                break;
//			                            }
//			                        }
			                        
			                        usuwanie_tickow_skret(&roznica, start_przod);
									obrot_przed_skret = obecny_obrot;
									skret = true;
				                    tick_start = 21;
				                    pcnt_unit_get_count(pcnt_unit, &tickCount);
				                    pcnt_unit_get_count(pcnt_unit, &tickCount2);
				                    while((tickCount2 - tickCount) < tick_start) {
										//printf("2\n");
				                        sterowanie_silnikami("lewo");
				                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
				                    }
				                    przejscie = false;
				                    sterowanie_silnikami("stop");
//				                    obecny_obrot = obecny_obrot + 90;
				                    vTaskDelay(200/portTICK_PERIOD_MS);
                        		}
//		                    	else if(Ultrasonic_data.Distance[0]/58.0 > 25.0)
//		                        {
//	                    			sterowanie_silnikami("stop");
//		                        	vTaskDelay(200/portTICK_PERIOD_MS);
//			                        usuwanie_tickow_skret(&roznica, start_przod);
//			                        obrot_przed_skret = obecny_obrot;
//			                        skret = true;          
//			                        tick_start = 12;
//			                        pcnt_unit_get_count(pcnt_unit, &tickCount);
//			                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
//			                        while((tickCount2 - tickCount) < tick_start) {
//			                            sterowanie_silnikami("lewo");
//			                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
//			                        }
//			                        sterowanie_silnikami("stop");
//			                        vTaskDelay(200/portTICK_PERIOD_MS);
////				                    obecny_obrot = obecny_obrot + 45;
//			                        
//
////									for(int i = 1; i<4; i++){
////			                            if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
////											przejscie = true;
////			                                break;
////			                            }
////			                        }
////			                        if(przejscie){break;}
//			                        
//			                        sterowanie_silnikami("stop");
//		                        	vTaskDelay(200/portTICK_PERIOD_MS);
//			                        usuwanie_tickow_skret(&roznica, start_przod);
//			                        obrot_przed_skret = obecny_obrot;
//			                        skret = true;          
//			                        tick_start = 12;
//			                        pcnt_unit_get_count(pcnt_unit, &tickCount);
//			                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
//			                        while((tickCount2 - tickCount) < tick_start) {
//			                            sterowanie_silnikami("prawo");
//			                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
//			                        }
//			                        sterowanie_silnikami("stop");
//			                        vTaskDelay(200/portTICK_PERIOD_MS);
////				                    obecny_obrot = obecny_obrot - 45;
//	
////									for(int i = 1; i<4; i++){
////			                            if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
////											przejscie = true;
////			                                break;
////			                            }
////			                        }
////			                        if(przejscie){break;}
//								}
								
								if((Ultrasonic_data.Distance[0]/58 > 30) && (Ultrasonic_data.Distance[4]/58 <= 15))
			                    {						
									// skręt w lewo o 90 st
									usuwanie_tickow_skret(&roznica, start_przod);
									obrot_przed_skret = obecny_obrot;
									skret = true;
				                    tick_start = 21;
				                    pcnt_unit_get_count(pcnt_unit, &tickCount);
				                    pcnt_unit_get_count(pcnt_unit, &tickCount2);
				                    while((tickCount2 - tickCount) < tick_start) {
										//printf("2\n");
				                        sterowanie_silnikami("lewo");
				                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
				                    }
				                    przejscie = false;
				                    sterowanie_silnikami("stop");
				                    obecny_obrot = obecny_obrot + 90;
				                    vTaskDelay(500/portTICK_PERIOD_MS);
				                    
				                    for(int i = 1; i<4; i++){
			                            if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
			                                sterowanie_silnikami("stop");
			                    			vTaskDelay(500/portTICK_PERIOD_MS);
			                                przejscie = true;
			                                break;
			                            }
			                        }
				                    
									// jazda prosto przez 200 ms
				                    sterowanie_silnikami("przod");
				                    vTaskDelay(200/portTICK_PERIOD_MS);
				                    
				                    for(int i = 1; i<4; i++){
			                            if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
			                                sterowanie_silnikami("stop");
			                    			vTaskDelay(500/portTICK_PERIOD_MS);
			                                przejscie = true;
			                                break;
			                            }
			                        }
				                    
									// skręt w prawo 90 st
			                        sterowanie_silnikami("stop");
			                    	vTaskDelay(500/portTICK_PERIOD_MS);
									usuwanie_tickow_skret(&roznica, start_przod);
									obrot_przed_skret = obecny_obrot;
									skret = true;
				                    tick_start = 21;
				                    pcnt_unit_get_count(pcnt_unit, &tickCount);
				                    pcnt_unit_get_count(pcnt_unit, &tickCount2);
				                    while((tickCount2 - tickCount) < tick_start) {
										//printf("2\n");
				                        sterowanie_silnikami("prawo");
				                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
				                    }
				                    przejscie = false;
				                    sterowanie_silnikami("stop");
				                    obecny_obrot = obecny_obrot - 90;
				                    vTaskDelay(500/portTICK_PERIOD_MS);
								}
//								else if(Ultrasonic_data.Distance[4]/58.0 > 25.0)
//		                        {
//		                       		sterowanie_silnikami("stop");
//		                        	vTaskDelay(200/portTICK_PERIOD_MS);
//			                        usuwanie_tickow_skret(&roznica, start_przod);
//			                        obrot_przed_skret = obecny_obrot;
//			                        skret = true;          
//			                        tick_start = 11; //20
//			                        pcnt_unit_get_count(pcnt_unit, &tickCount);
//			                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
//			                        while((tickCount2 - tickCount) < tick_start) {
//			                            sterowanie_silnikami("prawo");
//			                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
//			                        }
//			                        sterowanie_silnikami("stop");
//			                        vTaskDelay(200/portTICK_PERIOD_MS);
////				                    obecny_obrot = obecny_obrot - 45;
//	
////									for(int i = 1; i<4; i++){
////			                            if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
////											przejscie = true;
////			                                break;
////			                            }
////			                        }
////			                        if(przejscie){break;}
//	
//									sterowanie_silnikami("stop");
//		                        	vTaskDelay(200/portTICK_PERIOD_MS);
//			                        usuwanie_tickow_skret(&roznica, start_przod);
//			                        obrot_przed_skret = obecny_obrot;
//			                        skret = true;          
//			                        tick_start = 12;
//			                        pcnt_unit_get_count(pcnt_unit, &tickCount);
//			                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
//			                        while((tickCount2 - tickCount) < tick_start) {
//			                            sterowanie_silnikami("lewo");
//			                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
//			                        }
//			                        sterowanie_silnikami("stop");
//			                        vTaskDelay(200/portTICK_PERIOD_MS);
////				                    obecny_obrot = obecny_obrot + 45;
//			                        
////									for(int i = 1; i<4; i++){
////			                            if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
////											przejscie = true;
////			                                break;
////			                            }
////			                        }
////			                        if(przejscie){break;}
//								}
								
								for(int i = 1; i<4; i++){
		                            if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
										przejscie = true;
										sterowanie_silnikami("stop");
										vTaskDelay(500/portTICK_PERIOD_MS);
		                                break;
		                            }
		                        }
		                        
		                        
//			                    
//			                    dzony = time(NULL);
//							}
							
//							if(Ultrasonic_data.Distance[0]/58 > 50 && Ultrasonic_data.Distance[0]/58 < 100){przesz_po_lewej = true;}
//							if(Ultrasonic_data.Distance[4]/58 < 50 && Ultrasonic_data.Distance[4]/58 < 100){przesz_po_prawej = true;}
//							if(przesz_po_lewej)
//							{
//								sterowanie_silnikami("stop");
//	                        	vTaskDelay(200/portTICK_PERIOD_MS);
//		                        usuwanie_tickow_skret(&roznica, start_przod);
//		                        obrot_przed_skret = obecny_obrot;
//		                        skret = true;          
//		                        tick_start = 11;
//		                        pcnt_unit_get_count(pcnt_unit, &tickCount);
//		                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
//		                        while((tickCount2 - tickCount) < tick_start) {
//		                            sterowanie_silnikami("lewo");
//		                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
//		                        }
//		                        sterowanie_silnikami("stop");
//		                        vTaskDelay(200/portTICK_PERIOD_MS);
//			                    obecny_obrot = obecny_obrot + 45;
//							}
//							
//							if(przesz_po_prawej)
//							{
//								//
//								sterowanie_silnikami("stop");
//	                        	vTaskDelay(200/portTICK_PERIOD_MS);
//		                        usuwanie_tickow_skret(&roznica, start_przod);
//		                        obrot_przed_skret = obecny_obrot;
//		                        skret = true;          
//		                        tick_start = 9;
//		                        pcnt_unit_get_count(pcnt_unit, &tickCount);
//		                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
//		                        while((tickCount2 - tickCount) < tick_start) {
//		                            sterowanie_silnikami("prawo");
//		                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
//		                        }
//		                        sterowanie_silnikami("stop");
//		                        vTaskDelay(200/portTICK_PERIOD_MS);
//			                    obecny_obrot = obecny_obrot - 45;
//							}
                            
                            //przeszkoda_na_rogu[((Ultrasonic_data_t *)Data_struct)->Current_sensor] = 0;

//                        for(int i = 1; i<4; i++){
//                            if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
//                                sterowanie_silnikami("stop");
//                    			vTaskDelay(250/portTICK_PERIOD_MS);
//                                przejscie = true;
//                            }
//                        }
                        
//                        if(Ultrasonic_data.Distance[0]/58.0 <= 10.0){
//                            sterowanie_silnikami("stop");
//                    		vTaskDelay(250/portTICK_PERIOD_MS);
//                            przejscie = true;
//                            przesz_po_lewej = 1;
//                        }
//                        if(Ultrasonic_data.Distance[4]/58.0 <= 10.0)
//                        {
//                            sterowanie_silnikami("stop");
//                    		vTaskDelay(250/portTICK_PERIOD_MS);
//                            przejscie = true;
//                            przesz_po_prawej = 1;
//                        }
                    }
//                                sterowanie_silnikami("stop");
//                    			vTaskDelay(250/portTICK_PERIOD_MS);
                    przejscie = false;
//					printf("bingo\n");
                    //sterowanie_silnikami("tyl");
//                    if(odb_kat_adc_reading < ODB_THRESHOLD)
//                    {
//						//AWARYJNY xd
////						sterowanie_silnikami("tyl");
////						vTaskDelay(500/portTICK_PERIOD_MS);
//	                    sterowanie_silnikami("stop");
//	                    vTaskDelay(500/portTICK_PERIOD_MS); // lewo czasami ok czasami za mało, prawo za dużo
//                        // usuwanie_tickow_skret(&roznica, start_przod);
//                        // obrot_przed_skret = obecny_obrot;
//                        // skret = true;          
//                        // tick_start = 38;
//                        // pcnt_unit_get_count(pcnt_unit, &tickCount);
//                        // pcnt_unit_get_count(pcnt_unit, &tickCount2);
//                        // while((tickCount2 - tickCount) < tick_start) {
//                        //     sterowanie_silnikami("prawo");
//                        //     pcnt_unit_get_count(pcnt_unit, &tickCount2);
//                        // }
//	                    akcja = AWARYJNY_START;
//                        // sterowanie_silnikami("stop");
//	                    // vTaskDelay(500/portTICK_PERIOD_MS);
//                        // sterowanie_silnikami("przod");
//                        // vTaskDelay(500/portTICK_PERIOD_MS);
//                        // sterowanie_silnikami("stop");
//                        break;
//					}
//					if(odb_kat_adc_reading < ODB_THRESHOLD && na_planszy)
//			        {
//		                sterowanie_silnikami("stop");
//                        usuwanie_tickow_skret(&roznica, start_przod);
//						obrot_przed_skret = obecny_obrot;
//						skret = true;
//                        //pcnt_unit_get_count(pcnt_unit, &stop_przod);
//                        //pozycja.x = pozycja.x + (stop_przod - start_przod)*cos(obecny_obrot*M_PI/180.0);   
//                        //pozycja.y = pozycja.y + (stop_przod - start_przod)*sin(obecny_obrot*M_PI/180.0);   
////                      sterowanie_silnikami("tyl");
////                      vTaskDelay(250/portTICK_PERIOD_MS);      
//                        vTaskDelay(500/portTICK_PERIOD_MS);     
//                        tick_start = 38;
//                        pcnt_unit_get_count(pcnt_unit, &tickCount);
//                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
//                        while((tickCount2 - tickCount) < tick_start) {
//                        	sterowanie_silnikami("prawo");
//                        	pcnt_unit_get_count(pcnt_unit, &tickCount2);
//                        }
//                        sterowanie_silnikami("stop");
//                        vTaskDelay(1000/portTICK_PERIOD_MS);
//                        //akcja = STOP;
//                        obecny_obrot = obecny_obrot - 180;
//                        na_planszy = false;
//                        akcja = OMIJANIE_PRAWO;
//                           
//	    				break;
//					}





//					if(przesz_po_lewej && !przesz_po_prawej)
//					{
//						;;
//					}
//					else 
//					if(!przesz_po_lewej && przesz_po_prawej)
//					{
//						// skręt w prawo
//						sterowanie_silnikami("stop");
//                    	vTaskDelay(200/portTICK_PERIOD_MS);
//						usuwanie_tickow_skret(&roznica, start_przod);
//						obrot_przed_skret = obecny_obrot;
//						skret = true;
//	                    tick_start = 21;
//	                    pcnt_unit_get_count(pcnt_unit, &tickCount);
//	                    pcnt_unit_get_count(pcnt_unit, &tickCount2);
//	                    while((tickCount2 - tickCount) < tick_start) {
//							//printf("2\n");
//	                        sterowanie_silnikami("prawo");
//	                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
//	                    }
//	                    przejscie = false;
//	                    sterowanie_silnikami("stop");
//	                    obecny_obrot = obecny_obrot - 90;
//	                    vTaskDelay(200/portTICK_PERIOD_MS);
//	                    
//						// sprawdzenie odległości
//						for(int i = 1; i<4; i++){
//                            if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
//                                sterowanie_silnikami("stop");
//                    			vTaskDelay(250/portTICK_PERIOD_MS);
//                                przejscie = true;
//                                break;
//                            }
//                        }
//                        if(przejscie) // jeśli tak to obrót o 180
//                        {
//							sterowanie_silnikami("stop");
//                        	vTaskDelay(200/portTICK_PERIOD_MS);
//	                        usuwanie_tickow_skret(&roznica, start_przod);
//	                        obrot_przed_skret = obecny_obrot;
//	                        skret = true;          
//	                        tick_start = 38;
//	                        pcnt_unit_get_count(pcnt_unit, &tickCount);
//	                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
//	                        while((tickCount2 - tickCount) < tick_start) {
//	                            sterowanie_silnikami("prawo");
//	                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
//	                        }
//	                        sterowanie_silnikami("stop");
//	                        vTaskDelay(200/portTICK_PERIOD_MS);
//		                    obecny_obrot = obecny_obrot - 180;
//		                    
//		                    for(int i = 1; i<4; i++){
//	                            if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
//	                                sterowanie_silnikami("stop");
//	                    			vTaskDelay(250/portTICK_PERIOD_MS);
//	                                break;
//	                            }
//	                        }
//		                    
//							// jazda prosto przez 200 ms
//		                    sterowanie_silnikami("przod");
//		                    vTaskDelay(500/portTICK_PERIOD_MS);
//		                    
//		                    for(int i = 1; i<4; i++){
//	                            if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
//	                                sterowanie_silnikami("stop");
//	                    			vTaskDelay(250/portTICK_PERIOD_MS);
//	                                break;
//	                            }
//	                        }
//	                        
//							//		skręt w prawo
//							sterowanie_silnikami("stop");
//	                    	vTaskDelay(200/portTICK_PERIOD_MS);
//							usuwanie_tickow_skret(&roznica, start_przod);
//							obrot_przed_skret = obecny_obrot;
//							skret = true;
//		                    tick_start = 21;
//		                    pcnt_unit_get_count(pcnt_unit, &tickCount);
//		                    pcnt_unit_get_count(pcnt_unit, &tickCount2);
//		                    while((tickCount2 - tickCount) < tick_start) {
//								//printf("2\n");
//		                        sterowanie_silnikami("prawo");
//		                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
//		                    }
//		                    przejscie = false;
//		                    sterowanie_silnikami("stop");
//		                    obecny_obrot = obecny_obrot - 90;
//		                    vTaskDelay(200/portTICK_PERIOD_MS);
//						}
//						else // jeśli nie to skręt w lewo
//						{
//							usuwanie_tickow_skret(&roznica, start_przod);
//							obrot_przed_skret = obecny_obrot;
//							skret = true;
//		                    tick_start = 21;
//		                    pcnt_unit_get_count(pcnt_unit, &tickCount);
//		                    pcnt_unit_get_count(pcnt_unit, &tickCount2);
//		                    while((tickCount2 - tickCount) < tick_start) {
//								//printf("2\n");
//		                        sterowanie_silnikami("lewo");
//		                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
//		                    }
//		                    przejscie = false;
//		                    sterowanie_silnikami("stop");
//		                    obecny_obrot = obecny_obrot + 90;
//		                    vTaskDelay(200/portTICK_PERIOD_MS);
//						}
//						przejscie = 0;
//						przesz_po_lewej = 0;
//						przesz_po_prawej = 0;
//						break;
						
						
//						
//						// skręt w lewo o 90 st
//						usuwanie_tickow_skret(&roznica, start_przod);
//						obrot_przed_skret = obecny_obrot;
//						skret = true;
//	                    tick_start = 21;
//	                    pcnt_unit_get_count(pcnt_unit, &tickCount);
//	                    pcnt_unit_get_count(pcnt_unit, &tickCount2);
//	                    while((tickCount2 - tickCount) < tick_start) {
//							//printf("2\n");
//	                        sterowanie_silnikami("lewo");
//	                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
//	                    }
//	                    przejscie = false;
//	                    sterowanie_silnikami("stop");
//	                    obecny_obrot = obecny_obrot + 90;
//	                    vTaskDelay(200/portTICK_PERIOD_MS);
//	                    
//	                    for(int i = 1; i<4; i++){
//                            if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
//                                sterowanie_silnikami("stop");
//                    			vTaskDelay(250/portTICK_PERIOD_MS);
//                                przejscie = true;
//                                break;
//                            }
//                        }
//	                    
//						// jazda prosto przez 200 ms
//	                    sterowanie_silnikami("przod");
//	                    vTaskDelay(200/portTICK_PERIOD_MS);
//	                    
//	                    for(int i = 1; i<4; i++){
//                            if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
//                                sterowanie_silnikami("stop");
//                    			vTaskDelay(250/portTICK_PERIOD_MS);
//                                przejscie = true;
//                                break;
//                            }
//                        }
//	                    
//						// skręt w prawo 90 st
//                        sterowanie_silnikami("stop");
//                    	vTaskDelay(200/portTICK_PERIOD_MS);
//						usuwanie_tickow_skret(&roznica, start_przod);
//						obrot_przed_skret = obecny_obrot;
//						skret = true;
//	                    tick_start = 21;
//	                    pcnt_unit_get_count(pcnt_unit, &tickCount);
//	                    pcnt_unit_get_count(pcnt_unit, &tickCount2);
//	                    while((tickCount2 - tickCount) < tick_start) {
//							//printf("2\n");
//	                        sterowanie_silnikami("lewo");
//	                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
//	                    }
//	                    przejscie = false;
//	                    sterowanie_silnikami("stop");
//	                    obecny_obrot = obecny_obrot - 90;
//	                    vTaskDelay(200/portTICK_PERIOD_MS);
//					}
//					else if(przesz_po_lewej && przesz_po_prawej)
//					{
//						;;
//						//obrot o 180 (w prawo?) lub jazda do tyłu
//						//jazda dalej
//					}
										
                    usuwanie_tickow_skret(&roznica, start_przod);
					obrot_przed_skret = obecny_obrot;
					skret = true;
                    tick_start = 21;
                    pcnt_unit_get_count(pcnt_unit, &tickCount);
                    pcnt_unit_get_count(pcnt_unit, &tickCount2);
                    while((tickCount2 - tickCount) < tick_start) {
						//printf("2\n");
                        sterowanie_silnikami("prawo");
                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
                    }
                    przejscie = false;
                    sterowanie_silnikami("stop");
                    obecny_obrot = obecny_obrot - 90;
                    vTaskDelay(500/portTICK_PERIOD_MS);
                    //poprzednia_pozycja = pozycja;
                    start_omijania = true;
                    akcja = OMIJANIE_LEWO;
                    

                    // if(przejscie) {
                    //     if(countReset){
                    //         tick_start = 20;
                    //         sterowanie_silnikami("tyl");
                    //         vTaskDelay(500/portTICK_PERIOD_MS);
                    //         sterowanie_silnikami("stop");
                    //         tickCount = szczel_state;
                    //         countReset = false;
                    //     }
                    //     sterowanie_silnikami("prawo");
                    //     if(szczel_state >= tickCount + tick_start){
                    //         sterowanie_silnikami("stop");
                    //         countReset = true;
                    //         przejscie = false;
                    //         obecny_obrot = obecny_obrot - 90;
                    //         akcja = OMIJANIE_LEWO;
                    //     }
                    // }
                    // else {
                    //     sterowanie_silnikami("przod");
                    //     for(int i = 1; i<4; i++){
                    //         if(distance_cm[i] <= 20){
                    //             sterowanie_silnikami("stop");
                    //             przejscie = true;
                    //             countReset = true;
                    //         }
                    //     }
                    // }
                    
                break;
            case AWARYJNY_START:
                if(pseudotimer >=11000){
                    na_planszy = true;
                    usuwanie_tickow_skret(&roznica, start_przod);
                    obrot_przed_skret = obecny_obrot;
                    skret = true;
                    sterowanie_silnikami("stop");
                    vTaskDelay(1000/portTICK_PERIOD_MS);
                    if(((int)obecny_obrot+180)%360 > 90){
                        tick_start = 21;
                        pcnt_unit_get_count(pcnt_unit, &tickCount);
                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
                        while((tickCount2 - tickCount) < tick_start) {
                            sterowanie_silnikami("lewo");
                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
                        }
                        sterowanie_silnikami("stop");
                        obecny_obrot += 90;
                        akcja = AWARYJNY_JAZDA_PRAWO;
                    } else {
                        //tick_start = 38;
                        //pcnt_unit_get_count(pcnt_unit, &tickCount);
                        //pcnt_unit_get_count(pcnt_unit, &tickCount2);
                        //while((tickCount2 - tickCount) < tick_start) {
                        //    sterowanie_silnikami("prawo");
                        //    pcnt_unit_get_count(pcnt_unit, &tickCount2);
                        //}
                        sterowanie_silnikami("stop"); 
                        //obecny_obrot -= 180;
                        akcja = AWARYJNY_JAZDA_LEWO;
                    }
                    jazda_do_granicy = false;
                    zygzak_start = true;
                    awaria_wyznaczono_kierunek = true;
                    ble_uart_send((unsigned char*)"awaria", sizeof((unsigned char*)"awaria"));
                    pseudotimer = 0;
                    obroty_hall = 0;
                } else{
                    pseudotimer++;
                    hall_adc_reading = 0;
                    adc_oneshot_read(adc1_handle, HALL_ADC, &hall_adc_reading);
                    hall_adc_reading -= offset;

                    //hall_sum -= hall_readings[hall_index];
                    hall_readings[hall_index] = hall_adc_reading;
                    //hall_sum += hall_adc_reading;
                    hall_index = (hall_index + 1) % HALL_SAMPLE_COUNT;
                    
                    for(int i =0; i<HALL_SAMPLE_COUNT; i++){
                        hall_readings_sorted[i] = hall_readings[i];
                    }

                    qsort(hall_readings_sorted, HALL_SAMPLE_COUNT, sizeof(int), compare);
                    hall_median = hall_readings_sorted[HALL_SAMPLE_COUNT/2];


                // int avg_reading = hall_sum / HALL_SAMPLE_COUNT;
                    
        //						printf("%d\n", hall_adc_reading);
                    if(abs(hall_median) > HALL_THRESHOLD) {
                        hall_detections++;
                        if(hall_detections >= HALL_CONSECUTIVE) {
                            // True detection - handle finish line
                            sterowanie_silnikami("stop");
                            while(1);
                        }
                    } else {
                        if(pseudotimer == 10000 && obroty_hall < 2){
                            usuwanie_tickow_skret(&roznica, start_przod);
                            obrot_przed_skret = obecny_obrot;
                            skret = true;
                            tick_start = 20;
                            pcnt_unit_get_count(pcnt_unit, &tickCount);
                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
                            while((tickCount2 - tickCount) < tick_start) {
                                sterowanie_silnikami("prawo");
                                pcnt_unit_get_count(pcnt_unit, &tickCount2);
                            }
                            sterowanie_silnikami("stop");
                            obecny_obrot -= 90;
                            obroty_hall++;
                            pseudotimer = 0;
                        }
                        hall_detections = 0;
                    }
                }

                for(int i = 1; i<4; i++){
                   if(Ultrasonic_data.Distance[i]/58.0 <= 10.0){
	                   sterowanie_silnikami("stop");
	                   vTaskDelay(250/portTICK_PERIOD_MS);
	                   // pcnt_unit_get_count(pcnt_unit, &stop_przod);
	                   //pozycja.x = pozycja.x + (stop_przod - start_przod)*cos(obecny_obrot*M_PI/180.0);   
	                   //pozycja.y = pozycja.y + (stop_przod - start_przod)*sin(obecny_obrot*M_PI/180.0);
                   }
                }


                break;

                case AWARYJNY_JAZDA_LEWO:
                odb_kat_adc_reading = 0;
                adc_oneshot_read(adc1_handle, ODB_KAT_ADC, &odb_kat_adc_reading);			            

                if(!jazda_do_granicy){
                    if(zygzak_start){
                        pcnt_unit_get_count(pcnt_unit, &tickCount);
                        zygzak_start = false;
                    }
                    sterowanie_silnikami("przod");
                    pcnt_unit_get_count(pcnt_unit, &tickCount2);
                    if(odb_kat_adc_reading < ODB_THRESHOLD && tickCount2>=tickCount+20){
                        jazda_do_granicy = true;
                        zygzak_waitfor_hall = true;
                        zygzak_waitfor_hall_start = true;
                    }
                    if(tickCount2 >= tickCount + 40){
                        jazda_do_granicy = true;
                        zygzak_start = true;
                    }

                } else {
                    if(zygzak_start){
                        sterowanie_silnikami("stop");
                        vTaskDelay(500/portTICK_PERIOD_MS);
                        usuwanie_tickow_skret(&roznica, start_przod);
                        obrot_przed_skret = obecny_obrot;
                        skret = true;
                        pcnt_unit_get_count(pcnt_unit, &tickCount);
                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
                        while((tickCount2 - tickCount) < RIGHT_90DEG-1) {
                            sterowanie_silnikami("prawo");
                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
                        }
                        obecny_obrot -= 90;
                        sterowanie_silnikami("stop");
                        vTaskDelay(500/portTICK_PERIOD_MS);
                        zygzak_start = false;
                    }
                    if(!zygzak_waitfor_hall){
                        sterowanie_silnikami("przod");
                        if(odb_kat_adc_reading < ODB_THRESHOLD){
                            zygzak_waitfor_hall = true;
                            zygzak_waitfor_hall_start = true;
                        }
                    } else {
                        if(zygzak_waitfor_hall_start){
                            pseudotimer=0;
                            zygzak_waitfor_hall_start = false;
                        }
                        sterowanie_silnikami("stop");
                        if(pseudotimer>=11000){
                            zygzak_waitfor_hall = false;
                            zygzak_start = true;
                            jazda_do_granicy = false;
                        //     tick_start = 20;
                        //    pcnt_unit_get_count(pcnt_unit, &tickCount);
                        //    pcnt_unit_get_count(pcnt_unit, &tickCount2);
                        //    while((tickCount2 - tickCount) < tick_start) {
                        //        sterowanie_silnikami("lewo");
                        //        pcnt_unit_get_count(pcnt_unit, &tickCount2);
                        //    }
                        //   obecny_obrot += 90;
                           pseudotimer = 0;
                           obroty_hall = 0;
                           sterowanie_silnikami("stop"); 
                        } else {
                            pseudotimer++;
                            hall_adc_reading = 0;
                            adc_oneshot_read(adc1_handle, HALL_ADC, &hall_adc_reading);
                            hall_adc_reading -= offset;

                            //hall_sum -= hall_readings[hall_index];
                            hall_readings[hall_index] = hall_adc_reading;
                            //hall_sum += hall_adc_reading;
                            hall_index = (hall_index + 1) % HALL_SAMPLE_COUNT;
                            
                            for(int i =0; i<HALL_SAMPLE_COUNT; i++){
                                hall_readings_sorted[i] = hall_readings[i];
                            }

                            qsort(hall_readings_sorted, HALL_SAMPLE_COUNT, sizeof(int), compare);
                            hall_median = hall_readings_sorted[HALL_SAMPLE_COUNT/2];


                        // int avg_reading = hall_sum / HALL_SAMPLE_COUNT;
                            
                //						printf("%d\n", hall_adc_reading);
                            if(abs(hall_median) > HALL_THRESHOLD) {
                                hall_detections++;
                                if(hall_detections >= HALL_CONSECUTIVE) {
                                    // True detection - handle finish line
                                    sterowanie_silnikami("stop");
                                    while(1);
                                }
                            } else {
                                if(pseudotimer == 10000 && obroty_hall < 3){
                                    usuwanie_tickow_skret(&roznica, start_przod);
                                    obrot_przed_skret = obecny_obrot;
                                    skret = true;
                                    tick_start = 20;
                                    pcnt_unit_get_count(pcnt_unit, &tickCount);
                                    pcnt_unit_get_count(pcnt_unit, &tickCount2);
                                    while((tickCount2 - tickCount) < tick_start) {
                                        sterowanie_silnikami("prawo");
                                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
                                    }
                                    sterowanie_silnikami("stop");
                                    obecny_obrot -= 90;
                                    obroty_hall++;
                                    pseudotimer = 0;
                                }
                                hall_detections = 0;
                            }
                        }
                    }
                }
                for(int i = 1; i<4; i++){
                    if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
                        sterowanie_silnikami("stop");
                        vTaskDelay(500/portTICK_PERIOD_MS);
                        akcja = AWARYJNY_OMIJANIE_LEWO;
                        zygzak_waitfor_hall = false;
                        zygzak_start = true;
                        jazda_do_granicy = false;
                    }
                }
                break;
                case AWARYJNY_JAZDA_PRAWO:
                odb_kat_adc_reading = 0;
                adc_oneshot_read(adc1_handle, ODB_KAT_ADC, &odb_kat_adc_reading);			            
                if(!jazda_do_granicy){
                    if(zygzak_start){
                        pcnt_unit_get_count(pcnt_unit, &tickCount);
                        zygzak_start = false;
                    }
                    sterowanie_silnikami("przod");
                    pcnt_unit_get_count(pcnt_unit, &tickCount2);
                    if(odb_kat_adc_reading < ODB_THRESHOLD && tickCount2>=tickCount+20){
                        jazda_do_granicy = true;
                        zygzak_waitfor_hall = true;
                        zygzak_waitfor_hall_start = true;
                    }
                    if(tickCount2 >= tickCount + 20){
                        jazda_do_granicy = true;
                        zygzak_start = true;
                    }

                } else {
                    if(zygzak_start){
                        sterowanie_silnikami("stop");
                        vTaskDelay(500/portTICK_PERIOD_MS);
                        usuwanie_tickow_skret(&roznica, start_przod);
                        obrot_przed_skret = obecny_obrot;
                        skret = true;
                        tick_start = 23;
                        pcnt_unit_get_count(pcnt_unit, &tickCount);
                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
                        while((tickCount2 - tickCount) < tick_start) {
                            sterowanie_silnikami("lewo");
                            pcnt_unit_get_count(pcnt_unit, &tickCount2);
                        }
                        sterowanie_silnikami("stop");
                        obecny_obrot += 90;
                        vTaskDelay(500/portTICK_PERIOD_MS);
                        zygzak_start = false;
                    }
                    if(!zygzak_waitfor_hall){
                        sterowanie_silnikami("przod");
                        if(odb_kat_adc_reading < ODB_THRESHOLD){
                            zygzak_waitfor_hall = true;
                            zygzak_waitfor_hall_start = true;
                        }
                    } else {
                        if(zygzak_waitfor_hall_start){
                            pseudotimer = 0;
                            zygzak_waitfor_hall_start = false;
                        }
                        sterowanie_silnikami("stop");
                        //pcnt_unit_get_count(pcnt_unit, &tickCount2);
                        if(pseudotimer >= 11000){
                            zygzak_waitfor_hall = false;
                            zygzak_start = true;
                            jazda_do_granicy = false;
                            tick_start = 21;
                            pseudotimer=0;
                        //    pcnt_unit_get_count(pcnt_unit, &tickCount);
                        //    pcnt_unit_get_count(pcnt_unit, &tickCount2);
                        //    while((tickCount2 - tickCount) < tick_start) {
                        //        sterowanie_silnikami("prawo");
                        //        pcnt_unit_get_count(pcnt_unit, &tickCount2);
                        //    }
                        //    obecny_obrot -= 90;
                           obroty_hall = 0;
                           sterowanie_silnikami("stop"); 
                        } else {
                            pseudotimer++;
                            hall_adc_reading = 0;
                            adc_oneshot_read(adc1_handle, HALL_ADC, &hall_adc_reading);
                            hall_adc_reading -= offset;

                            //hall_sum -= hall_readings[hall_index];
                            hall_readings[hall_index] = hall_adc_reading;
                            //hall_sum += hall_adc_reading;
                            hall_index = (hall_index + 1) % HALL_SAMPLE_COUNT;
                            
                            for(int i =0; i<HALL_SAMPLE_COUNT; i++){
                                hall_readings_sorted[i] = hall_readings[i];
                            }

                            qsort(hall_readings_sorted, HALL_SAMPLE_COUNT, sizeof(int), compare);
                            hall_median = hall_readings_sorted[HALL_SAMPLE_COUNT/2];


                        // int avg_reading = hall_sum / HALL_SAMPLE_COUNT;
                            
                //						printf("%d\n", hall_adc_reading);
                            if(abs(hall_median) > HALL_THRESHOLD) {
                                hall_detections++;
                                if(hall_detections >= HALL_CONSECUTIVE) {
                                    // True detection - handle finish line
                                    sterowanie_silnikami("stop");
                                    while(1);
                                }
                            } else {
                                if(pseudotimer == 10000 && obroty_hall < 1){
                                    usuwanie_tickow_skret(&roznica, start_przod);
                                    obrot_przed_skret = obecny_obrot;
                                    skret = true;
                                    tick_start = 20;
                                    pcnt_unit_get_count(pcnt_unit, &tickCount);
                                    pcnt_unit_get_count(pcnt_unit, &tickCount2);
                                    while((tickCount2 - tickCount) < tick_start) {
                                        sterowanie_silnikami("prawo");
                                        pcnt_unit_get_count(pcnt_unit, &tickCount2);
                                    }
                                    sterowanie_silnikami("stop");
                                    obecny_obrot -= 90;
                                    obroty_hall++;
                                    pseudotimer = 0;
                                }
                                hall_detections = 0;
                            }
                        }
                    }
                }
                for(int i = 1; i<4; i++){
                    if(Ultrasonic_data.Distance[i]/58.0 <= 20.0){
                        sterowanie_silnikami("stop");
                        vTaskDelay(500/portTICK_PERIOD_MS);
                        akcja = AWARYJNY_OMIJANIE_PRAWO;
                        zygzak_waitfor_hall = false;
                        zygzak_start = true;
                        jazda_do_granicy = false;
                    }
                }
                break;
                case AWARYJNY_OMIJANIE_LEWO:
                break;
                case AWARYJNY_OMIJANIE_PRAWO:
                break;
                case AWARYJNY_ROWNOLEGLY_BOK:
                break;

            }
			pcnt_unit_get_count(pcnt_unit, &stop_przod); 
            if(start_przod != stop_przod){
				if(!skret){
						pozycja.x = pozycja.x + (stop_przod - start_przod)*cos(obecny_obrot*M_PI/180.0);   
				        pozycja.y = pozycja.y + (stop_przod - start_przod)*sin(obecny_obrot*M_PI/180.0);
				} else { 
				        pozycja.x = pozycja.x + roznica*cos(obrot_przed_skret*M_PI/180.0);   
				        pozycja.y = pozycja.y + roznica*sin(obrot_przed_skret*M_PI/180.0);
				        skret = false;
				}
				start_przod = stop_przod; 
                
            }
            obecny_obrot = (obecny_obrot>=360) ? (obecny_obrot - 360):obecny_obrot;
            obecny_obrot = (obecny_obrot<0) ? (360+obecny_obrot):obecny_obrot;
        }
        while(1){/*printf("koniec trasy");*/}
}
