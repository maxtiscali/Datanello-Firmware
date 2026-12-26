/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @version        : v3.5 FLOW (Architettura Modulare MEMORIE SEMPRE ALIMENTATE HW V19 E SUPERIORI webserr 3.1 flow)
 * @author         : [MAX]
 * @brief          : FIRMWARE "DATANELLO HTTP_NBio-T_MQTT_SLAVE"
 * @description    :
 * Firmware avanzato progettato per il monitoraggio idrico e industriale.
 * Lavora in tandem con un ESP32 (Webserver locale) e un Modem LTE Quectel EG800/BG95.
 *
 * --- FUNZIONALITA' PRINCIPALI ---
 * 1. ACQUISIZIONE DATI E CONTROLLO I/O (HARDWARE MODULARE COMPONIBILE):
 * - Fino a 4x Schede Analogiche Plug-In (4-20mA / 0-10V) configurabili singolarmente.
 * - Fino a 1x Scheda Digital In da 6 Canali (Contatori bi-direzionali, frequenza, ON/OFF).
 * - Fino a 1x Scheda Digital Out da 6 Canali (Duplicatore impulsi hw, mirror allarmi).
 * * L'hardware è espandibile: si montano solo i moduli fisicamente necessari all'impianto.
 *
 * 2. COMUNICAZIONE INDUSTRIALE (RS485):
 * - 32x Nodi Modbus Master (Lettura sensori esterni con parsing float/int automatico e protocollo Nivus KDO).
 * - 1x Nodo Modbus Slave (Interrogazione da PLC/SCADA esterni, mappa Float32 IEEE 754, Wake-Up Hardware).
 *
 * 3. ELABORAZIONE & MATEMATICA:
 * - Motore Matematico per calcolo portate e volumi netti (Maschere +/-).
 * - Canale "Area-Velocità" e "Stramazzi" integrato per calcolo portate a pelo libero.
 * - Rilevamento automatico Flusso Minimo Notturno (MNF).
 * - Rilevamento adattivo picchi anomali di portata.
 *
 * 4. MEMORIZZAZIONE (Gestione Ibrida):
 * - Buffer circolare in FRAM I2C (salvataggi frequenti senza usura).
 * - Offload ciclico su memoria SPI Flash W25Q64/128 (8/16 MB) per storico a lungo termine.
 * - Salvataggio in Deep-Power-Down (0xB9) della Flash per evitare latch-up.
 *
 * 5. CONNETTIVITA' CLOUD & ALLARMI (Modem Quectel):
 * - Sincronizzazione automatica RTC via NTP globale.
 * - Invio pacchetti dati multi-variabile in formato JSON verso SERVER 1 (HTTP POST o MQTT).
 * - Invio "Copia Carbone" simultanea verso SERVER 2 (HTTP POST di backup).
 * - Ottimizzazione Payload: Setup inviato solo 1 volta al giorno (risparmio dati e API).
 * - Downlink comandi remoti da Ubidots (HTTP/HTTPS GET).
 * - "Finestra Manutenzione": Mantenimento rete attiva 5 min per ricezione comandi rapidi.
 * - Motore SMS integrato per notifiche allarmi su 3 numeri in cascata.
 *
 * 6. FOTA (Firmware Over-The-Air) MULTI-LIVELLO:
 * - Aggiornamento remoto del firmware STM32 (scaricato via HTTPS da GitHub).
 * - Aggiornamento remoto del firmware del co-processore ESP32 (scaricato e travasato via seriale).
 * - Aggiornamento remoto della Configurazione Binaria (per ripristini o setup di massa).
 *
 * 7. RISPARMIO ENERGETICO AVANZATO:
 * - Modalità "Letargo" (STOP Mode) con spegnimento fisico totale di tutte le sezioni di alimentazione periferiche.
 * - Gestione intelligente del Floating Pin (Spegnimento preventivo USART3 e pull-down TX ESP32).
 * - Risveglio programmato tramite timer RTC interno o Wake-Up Hardware.
 * - "Scudi Anti-Blocco": Finestra temporale di 5s per interrogazioni Modbus Slave e Uscite Digitali (100ms).
 *
 * --- MAPPATURA MODBUS SLAVE (Porta USART6 - Nodi Esterni / PLC) ---
 * Funzione Supportata : 0x03 (Read Holding Registers)
 * Formato Dati        : Float32 (IEEE 754) -> 2 Registri (4 Byte) per misura
 * Ordine Byte         : Big-Endian / Little-Endian gestibile dal PLC master (Nativo STM32: DCBA)
 *
 * INDIRIZZI REGISTRI (Decimale):
 * [100 - 101] -> Canale Analogico 1 (A1)
 * [102 - 103] -> Canale Analogico 2 (A2)
 * [104 - 105] -> Canale Analogico 3 (A3)
 * [106 - 107] -> Canale Analogico 4 (A4)
 *
 * [200 - 201] -> Portata Netta Digitale 1 (D1)
 * [202 - 203] -> Portata Netta Digitale 2 (D2)
 * [204 - 205] -> Portata Netta Digitale 3 (D3)
 * [206 - 207] -> Portata Netta Digitale 4 (D4)
 * [208 - 209] -> Portata Netta Digitale 5 (D5)
 * [210 - 211] -> Portata Netta Digitale 6 (D6)
 *
 * [220 - 221] -> Totalizzatore Netto Digitale 1 (D1_TOT)
 * [222 - 223] -> Totalizzatore Netto Digitale 2 (D2_TOT)
 * [224 - 225] -> Totalizzatore Netto Digitale 3 (D3_TOT)
 * [226 - 227] -> Totalizzatore Netto Digitale 4 (D4_TOT)
 * [228 - 229] -> Totalizzatore Netto Digitale 5 (D5_TOT)
 * [230 - 231] -> Totalizzatore Netto Digitale 6 (D6_TOT)
 *
 * [300 - 301] -> Portata Netta Motore Matematico (MATH_PRT)
 * [302 - 303] -> Totalizzatore Netto Motore Matematico (MATH_TOT)
 *
 * [400 - 463] -> Nodi Modbus Master da M1 a M32 (2 Registri ciascuno)
 *
 * [900]       -> Tensione Batteria Tampone CR2032 (VBAT moltiplicata x 100, formato Int16)
 * [901]       -> Tensione Batteria Principale (VBAT_MAIN moltiplicata x 100, formato Int16)
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <stddef.h>
#include <time.h>
#include <math.h> // <--- AGGIUNTA LIBRERIA PER TRIGONOMETRIA
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
// --- CONFIGURAZIONE NON COMPRESSA (Previene il crash della CPU sui float) ---

#pragma pack(push, 1)

typedef struct {
	uint8_t enabled;
	uint8_t tipo;
	float offset;
	float fondo_scala;
	float valore_filtrato;
	uint8_t primo_giro;
	float offset_lettura;
	uint8_t warmup_sec;
} CanaleAna;

typedef struct {
	uint8_t enabled;
	uint8_t modo;
	uint8_t campioni_allarme;
	float peso_impulso;
	uint8_t unita_tempo;
	float molt_tot;
	uint8_t pin_dir;
	uint8_t logica_dir;
} CanaleDig;

typedef struct {
	uint8_t enabled;
	uint8_t slave_id;
	uint8_t funzione;
	uint16_t registro;
	uint8_t tipo_dato;
	uint8_t plc_format;
	float moltiplicatore;
	float offset;
} NodoModbus;

//#pragma pack(push, 1)

typedef struct {
	char versione_fw[16];
	char versione_hw[16];
	char nome_dispositivo[32];
	uint32_t intervallo_campionamento_ms;
	uint8_t modo_lavoro;
	uint32_t intervallo_invio_minuti;
	uint8_t usa_ora_locale;
	char wifi_ssid[32];
	char wifi_pass[64];
	char apn_modem[32];
	uint8_t protocollo_invio;
	char ip_server[64];
	uint16_t porta_server;
	char api_key[64];
	char mqtt_client_id[64];
	char mqtt_user[64];
	char mqtt_pass[64];
	char mqtt_topic[64];
	uint8_t abilita_sms;
	char telefono_1[16];
	char telefono_2[16];
	char telefono_3[16];
	uint8_t al_ch[3];
	uint8_t al_segno[3];
	float al_valore[3];
	char al_testo[3][40];
	uint8_t abilita_email;
	uint8_t mnf_abilitato;
	uint8_t mnf_ora_inizio;
	uint8_t mnf_ora_fine;
	uint8_t mnf_intervallo;
	uint8_t picco_abilitato;
	float picco_soglia;
	uint8_t picco_campioni;
	uint32_t mb_baudrate;
	uint8_t mb_parity;
	uint8_t mb_stopbits;
	uint16_t mb_timeout_ms;
	uint16_t mb_warmup_sec;
	float cal_offset[4];
	float cal_gain[4];
	CanaleAna canali_A[4];
	CanaleDig canali_D[6];
	NodoModbus canali_M[32];
	uint8_t rtc_sincronizzato;
	uint8_t ultimo_sync_giorno;
	uint8_t modem_abilitato;
	uint8_t trace_mode;
	uint64_t ultimo_cmd_eseguito;
	uint8_t math_en;
	uint64_t math_mask_p; // <--- PORTATA A 64 BIT
	uint64_t math_mask_n; // <--- PORTATA A 64 BIT
	uint8_t mnf_mask_A[4];
	uint8_t mnf_mask_D[6];
	uint8_t mnf_mask_math;
	uint8_t mnf_mask_M[32];
	uint8_t server2_en;
	char ip_server2[64];
	uint16_t porta_server2;
	char api_key2[64];
	uint8_t mbs_en;
	uint8_t mbs_id;
	uint32_t mbs_baud;
	uint8_t mbs_par;
	uint8_t mbs_stop;
	uint8_t out_mirror[6]; // <--- NUOVA RIGA: Memorizza quale ingresso specchiare
	float cal_vbat_offset; // <--- AGGIUNTA
	float cal_vbat_gain;   // <--- AGGIUNTA
	// --- NUOVI PARAMETRI AREA-VELOCITA' (FLOW) E STRAMAZZI ---
		uint8_t av_en;         // 0=Off, 1=Area-Vel, 2=Stramazzi
		uint8_t av_profilo;    // 0=Tubo, 1=Rett, 2=Trap, 3=Ovoide, 4=U...
		uint8_t av_liv_src;    // Sorgente Livello
		uint8_t av_vel_src;    // Sorgente Velocita
		uint8_t av_unit;       // 0=m3/h, 1=m3/s, 2=l/s
		uint8_t av_tot_unit;   // 0=m3, 1=Litri
		float av_dim1;         // Base Minore / Diametro
		float av_dim2;         // Base Maggiore (Trapezio)
		float av_dim3;         // Altezza Massima (Trapezio)
		float av_dim4;         // <--- NUOVO: Altezza Max Tubo (tetto anti-pressione)
				float av_sens_off;     // Posizione Sensore dal fondo
				float av_sludge;       // Livello Depositi (Fango)
				float av_calib;        // Calibrazione software lettura sensore (+/-)
				// --- NUOVI ARRAY GEOMETRIA LIBERA ---
					float av_free_h[10];   // Tabella Altezze
					float av_free_w[10];   // Tabella Larghezze
				// ---------------------------------------------------------
					// --- NUOVI PARAMETRI SMS INTELLIGENTI (7 byte) ---
					    uint8_t sms_max_giorno;       // Limite SMS/Giorno (es. 5)
					    uint8_t al_campioni_on[3];    // Campionamenti consecutivi fuori soglia per scattare
					    uint8_t al_campioni_off[3];   // Campionamenti consecutivi dentro soglia per rientrare
					    uint8_t mqtt_retain;          // <--- NUOVO FLAG RETAIN

					            uint8_t reserved_future[114]; // <--- SCESO A 114!
					    uint32_t crc;
					} SystemConfig;
#pragma pack(pop)

					// --- DATALOGGER COMPRESSO A MANO (Per la scrittura su Flash) ---
					#pragma pack(push, 1)
					typedef struct {
						uint32_t timestamp;
						float analogici[4];
						uint8_t digital_state;
						uint8_t sent_flag;
						uint8_t padding1[2]; // <-- Magia che tiene i float allineati
						float portata[6];
						uint64_t totalizzatore[6];
						float modbus[32];
						float vbat;
						double math_tot;
						float math_portata;
						float portata_neg[6];
						uint64_t totalizzatore_neg[6];
						float vbat_main;       // Batteria Esterna (PC4)
						float vbat_int;        // Batteria Interna (PB1)
						uint8_t reserved[28];  // Sceso da 32 a 28 per mantenere invariata la dimensione
						uint32_t crc;
					} LogRecord;
					#pragma pack(pop)




typedef enum {
	MDM_STATE_POWER_OFF,
	MDM_STATE_POWER_ON,
	MDM_STATE_INIT,
	MDM_STATE_NET_WAIT,
	MDM_STATE_HTTP_CONFIG,
	MDM_STATE_NTP_REQUEST,
	MDM_STATE_NTP_WAIT,
	MDM_STATE_HTTP_CONFIG_2,
	MDM_STATE_STREAMING,
	MDM_STATE_WAIT_REPLY,
	MDM_STATE_HTTP_DOWNLINK,
	MDM_STATE_WAIT_DOWNLINK,
	MDM_STATE_SMS_SETUP,
	MDM_STATE_SMS_TEXT,
	MDM_STATE_SMS_WAIT,
	// --- NUOVI STATI MQTT ---
	MDM_STATE_MQTT_OPEN,
	MDM_STATE_MQTT_OPEN_WAIT,
	MDM_STATE_MQTT_CONN,
	MDM_STATE_MQTT_CONN_WAIT,
	MDM_STATE_MQTT_PUB_SETUP,
	MDM_STATE_MQTT_PUB_SETUP_WAIT,
	MDM_STATE_MQTT_PUB_DATA,
	MDM_STATE_MQTT_PUB_DATA_WAIT,
	MDM_STATE_MQTT_DISC,
	// ------------------------
	MDM_STATE_SHUTDOWN
} MdmState_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define FRAM_ADDR 0xA0
#define MAGIC_WORD 0xCAFEBABE
#define LOG_START_ADDR 0x0A00
#define W25Q_WRITE_ENABLE 0x06
#define W25Q_READ_STAT1 0x05
#define W25Q_PAGE_PROGRAM 0x02
#define W25Q_SECTOR_ERASE 0x20
#define W25Q_READ_DATA 0x03
#define W25Q_MAX_ADDRESS 8388608
#define W25Q_LOG_START_ADDR 0x100000
#define FW_VER_STM 3.5f
#define FW_VER_ESP 3.1f
#define FRAM_FOTA_DONE_ADDR 0x18
#define FOTA_DONE_MAGIC 0xF07A0001


// --- SCUDO CONTRO I BUG DI CUBEMX ---
#ifndef DI1_Pin
#define DI1_Pin GPIO_PIN_9
#define DI2_Pin GPIO_PIN_10
#define DI3_Pin GPIO_PIN_11
#define DI4_Pin GPIO_PIN_12
#define DI5_Pin GPIO_PIN_13
#define DI6_Pin GPIO_PIN_14
#endif
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

IWDG_HandleTypeDef hiwdg;

RTC_HandleTypeDef hrtc;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart4;
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
UART_HandleTypeDef huart6;

/* USER CODE BEGIN PV */

uint8_t is_bg95 = 0; // 0 = EG800/Altro, 1 = BG95 rilevato

volatile uint8_t richiesta_salvataggio_tot = 0; // <--- FLAG PER IL SALVATAGGIO

// Struttura super-leggera solo per i totalizzatori
#pragma pack(push, 1)
typedef struct {
	uint64_t tot[6];
	uint64_t tot_neg[6];
	double math_tot;
	uint32_t crc;
} LiveTot;
#pragma pack(pop)

char device_label[32] = "datanello"; // Variabile per l'ID univoco su Ubidots
char serial_number[16] = "000000000";
uint8_t richiesta_fota_esp = 0;
IWDG_HandleTypeDef hiwdg;  // <-- VARIABILE WATCHDOG
uint8_t forza_ntp_manuale = 0;
uint8_t flag_invia_report = 0;
uint8_t flag_invia_fw_only = 0;
uint32_t timer_salvataggio = 0;
volatile uint8_t esp_abilitato = 1;
uint32_t timer_spegnimento_esp = 0;
SystemConfig sys_cfg;
LogRecord current_log;

volatile uint8_t richiesta_reset_tot[6] = { 0, 0, 0, 0, 0, 0 };
volatile uint8_t richiesta_reset_math = 0;
uint8_t flag_invia_mnf = 0;
float mnf_min_A[4] = { 99999.0f, 99999.0f, 99999.0f, 99999.0f };
float mnf_min_D[6] = { 99999.0f, 99999.0f, 99999.0f, 99999.0f, 99999.0f,
		99999.0f };
float mnf_min_math = 99999.0f;
float mnf_min_M[32] = { [0 ... 31] = 99999.0f };

#define MAX_CAMPIONI_PICCO 10
float storico_math[MAX_CAMPIONI_PICCO] = { 0 };
uint8_t indice_storico_math = 0;
uint8_t campioni_raccolti_math = 0;
uint8_t allarme_picco_attivo = 0;

volatile uint8_t rx_byte_esp;
volatile char rx_buffer_esp[1024];
volatile uint8_t rx_idx_esp = 0;
volatile uint32_t debug_esp_rx_count = 0;
volatile uint32_t debug_esp_err_count = 0;

volatile uint8_t rx_byte_debug;
volatile char rx_buffer_debug[256];
volatile uint8_t rx_idx_debug = 0;

volatile uint8_t rx_byte_modem;
volatile char mdm_rx_buf[1024];
volatile uint16_t mdm_rx_idx = 0;
volatile uint8_t cmd_ready = 0;
volatile uint8_t cmd_ready_debug = 0;

MdmState_t mdm_state = MDM_STATE_POWER_OFF;
uint32_t mdm_timer = 0;
uint8_t mdm_net_retries = 0;
uint8_t mdm_task_active = 0;
uint8_t mdm_bloccato_errore_fatale = 0;
uint32_t timer_fine_caffe = 0;
uint8_t flag_invia_caffe = 0;
volatile uint8_t richiesta_invio_dati = 0;
uint8_t richiesta_csq = 0;
volatile uint8_t tentativi_invio_falliti = 0;
volatile uint8_t richiesta_abort = 0;
volatile uint32_t uart2_cooldown = 0;
volatile uint32_t uart3_cooldown = 0;
volatile uint32_t uart4_cooldown = 0;

// Variabili per Motore SMS e Diagnostica LED3
volatile uint8_t richiesta_invio_sms = 0;
uint8_t indice_allarme_scattato = 0;
float valore_allarme_scattato = 0.0f;
uint8_t sms_phone_idx = 0;
uint8_t sms_inviati_oggi = 0;
uint8_t sms_count_on[3] = {0, 0, 0};
uint8_t sms_count_off[3] = {0, 0, 0};
uint8_t stato_allarme[3] = {0, 0, 0};
uint8_t err_fram = 0;
uint8_t err_spi = 0;
volatile uint8_t wifi_client_connesso = 0;

uint32_t prossimo_log_epoch = 0;
uint32_t prossimo_invio_epoch = 0;
uint8_t fase_warmup = 0;
uint32_t timer_warmup_modbus = 0;
volatile uint8_t richiesta_risveglio = 0;
volatile uint32_t last_irq_time[6] = { 0, 0, 0, 0, 0, 0 };
volatile uint32_t out_timer[6] = { 0, 0, 0, 0, 0, 0 };
volatile uint8_t out_state[6] = { 0, 0, 0, 0, 0, 0 };
volatile uint8_t rx_byte_mbs;
volatile uint8_t mbs_rx_buf[256];
volatile uint16_t mbs_rx_idx = 0;
volatile uint32_t mbs_last_rx_time = 0;
volatile uint32_t timer_scudo_mbs = 0;
volatile uint8_t flag_stampa_wk = 0;

// ==========================================
// VARIABILI MODBUS MASTER ASINCRONO (V2.7)
// ==========================================
typedef enum {
	MB_IDLE,       // Nessuna interrogazione in corso
	MB_TX,         // Trasmissione in corso
	MB_WAIT_RX,    // In attesa di ricevere la risposta
	MB_DONE,       // Ricezione completata (da processare)
	MB_ERROR       // Errore o Timeout
} ModbusState_t;

volatile ModbusState_t mb_master_state = MB_IDLE;
volatile uint8_t mb_current_node = 0;      // Indice del nodo che stiamo interrogando (da 0 a 7)

volatile uint8_t rx_byte_modbus;           // Singolo byte in arrivo dalla UART1
volatile uint8_t mb_rx_buf[256];           // Buffer di ricezione Modbus
volatile uint16_t mb_rx_idx = 0;           // Cursore del buffer
volatile uint16_t mb_expected_bytes = 0;   // Quanti byte ci aspettiamo di ricevere

uint32_t mb_timer_start = 0;               // Timer per gestire il timeout senza bloccare
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_UART4_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_TIM3_Init(void);
static void MX_RTC_Init(void);
static void MX_USART6_UART_Init(void);
static void MX_IWDG_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
static void MX_IWDG_Init(void); // <-- PROTOTIPO WATCHDOG
void Processa_Modbus_Slave(void);
void Gestione_LED(void);
void Check_Capacita_Flash(void);
uint32_t Calcola_CRC32(uint8_t *dati, uint16_t lunghezza);
uint16_t Calcola_CRC16_Modbus(uint8_t *buf, uint16_t len);
float Calcola_Area_Velocita(void);
void Gestione_Modbus_Master_Task(void);
float Leggi_Batteria_RTC(void);
float Leggi_Batteria_Principale(void);
float Leggi_Batteria_Interna(void);
float calcolaTensioneReale(float v_pin);
float calcolaCorrenteReale(float v_pin);
uint8_t Batteria_Esterna_Presente(void);
void Applica_Stato_Sensori(void);
void Applica_Power_Management(void);
void Entra_In_Letargo(void);
void elabora_comando_esp(char *cmd);
void Invia_Sync_a_ESP32(void);
void W25Q_PrendiBus(void);
void W25Q_RilasciaBus(void);
void W25Q_WriteEnable(void);
void W25Q_WaitForWriteEnd(void);
void W25Q_EraseSector(uint32_t addr);
void W25Q_WritePage(uint32_t addr, uint8_t *data, uint16_t sz);
void W25Q_ReadData(uint32_t addr, uint8_t *data, uint16_t sz);
void FRAM_Write32(uint16_t mem_addr, uint32_t val);
uint32_t FRAM_Read32(uint16_t mem_addr);
void Save_Config_To_FRAM(void);
void Load_Config_From_FRAM(void);
void Check_First_Boot(void);
void Test_Memorie(void);
void Log_To_FRAM(void);
void Scarica_FRAM_Su_Flash(void);
uint32_t rtc_to_epoch(uint8_t year, uint8_t month, uint8_t day, uint8_t hour,
		uint8_t min, uint8_t sec);
void Svuota_Buffer_Modem(void);
void Invia_Comando_Modem(const char *cmd);
uint8_t Attendi_Risposta_Modem(const char *atteso1, const char *atteso2,
		uint32_t timeout);
void Gestione_Modem_Task(void);
void Genera_Stringa_Configurazione(char *payload);
uint8_t Forza_Rete_Veloce_FOTA(void);
void Scarica_Nuovo_Firmware_FOTA(uint32_t fw_size);
uint8_t Scarica_Firmware_ESP32(uint32_t fw_size);
void Ripristina_Totalizzatori(void);
void Salva_Tot_Live_FRAM(void);

void Sincronizza_RTC_da_NTP(char *ntp_str, uint8_t *out_day) {
	char *start = strchr(ntp_str, '"');
	if (start != NULL) {
		start++;
		int y, m, d, h, min, s;
		if (sscanf(start, "%d/%d/%d,%d:%d:%d", &y, &m, &d, &h, &min, &s) == 6) {
			if (y >= 2000)
				y -= 2000;
			RTC_TimeTypeDef sTime = { 0 };
			RTC_DateTypeDef sDate = { 0 };
			sTime.Hours = h;
			sTime.Minutes = min;
			sTime.Seconds = s;
			HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BIN);

			sDate.Year = y;
			sDate.Month = m;
			sDate.Date = d;
			sDate.WeekDay = RTC_WEEKDAY_MONDAY; // <--- LA RIGA MAGICA SALVAVITA!

			HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BIN);
			*out_day = (uint8_t) d;

			uint32_t int_s = sys_cfg.intervallo_campionamento_ms / 1000;
						if (int_s == 0) int_s = 60;
						uint32_t new_now = rtc_to_epoch(sDate.Year, sDate.Month, sDate.Date, sTime.Hours, sTime.Minutes, sTime.Seconds);
						prossimo_log_epoch = (((new_now + 10) / int_s) + 1) * int_s;

						if (sys_cfg.rtc_sincronizzato == 0) {
							prossimo_invio_epoch = 0;
							fase_warmup = 0;
						}

			sys_cfg.rtc_sincronizzato = 1;
			Invia_Sync_a_ESP32();
			HAL_UART_Transmit(&huart2,
					(uint8_t*) "\r\n[MDM] Orologio STM32 Sincronizzato con UTC Globale (NTP)!\r\n",
					61, 100);
		}
	}
}
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// --- VARIABILI MOTORE DATALOGGER ASINCRONO ---
uint64_t vecchi_impulsi_log[6] = {0};
uint64_t vecchi_impulsi_neg_log[6] = {0};
float vecchi_valori_modbus[32] = { 0.0f };
uint32_t vecchio_tempo_log = 0;
uint64_t ultimi_impulsi_stampati[6] = {0};
uint64_t ultimi_impulsi_neg_stampati[6] = {0};

void Debug_Step(const char *step_name) {
	char msg[128];
	snprintf(msg, sizeof(msg), "\r\n[SYS] %s\r\n", step_name);
	HAL_UART_Transmit(&huart2, (uint8_t*) msg, strlen(msg), 500);
	HAL_UART_Transmit(&huart3, (uint8_t*) msg, strlen(msg), 500); // <-- Specchio su Web!
}

uint32_t timer_warmup_A[4] = {0, 0, 0, 0}; // Timer per i 4 ingressi analogici

// Array rimossi. La macchina si baserà sul vero orologio interno.
uint32_t Calcola_Warmup_Massimo(void) {
	uint32_t w_max = 0; // Niente più 5 secondi forzati!

	// 1. Controlla la rete Modbus Master (+1s extra di polling ogni 4 nodi attivi)
		uint8_t nodi_mb = 0;
		for (int i = 0; i < 32; i++) {
			if (sys_cfg.canali_M[i].enabled) nodi_mb++;
		}
		if (nodi_mb > 0) {
			uint32_t w_mb = sys_cfg.mb_warmup_sec + (nodi_mb / 4);
			if (w_mb > w_max) {
				w_max = w_mb;
			}
		}

	// 2. Controlla le sonde Analogiche
	for (int i = 0; i < 4; i++) {
		if (sys_cfg.canali_A[i].enabled) {
			if (sys_cfg.canali_A[i].warmup_sec > w_max) {
				w_max = sys_cfg.canali_A[i].warmup_sec; // Niente più +2
			}
		}
	}

	return w_max;
}

void Esegui_Core_Tasks(void) {
	// ---> INIZIO MODIFICA: RISPETTO DEL SEMAFORO <---
	    if (mdm_bloccato_errore_fatale == 1) {
	        return; // Esce subito, senza toccare la memoria!
	    }
	    RTC_DateTypeDef sDate = {0}; // <--- INIZIALIZZA A ZERO PER SICUREZZA
	    	RTC_TimeTypeDef sTime = {0};
	HAL_RTC_GetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
	HAL_RTC_GetDate(&hrtc, &sDate, RTC_FORMAT_BIN);
	uint32_t adesso = rtc_to_epoch(sDate.Year, sDate.Month, sDate.Date,
			sTime.Hours, sTime.Minutes, sTime.Seconds);

	// ---> INIZIO DI AZZERAMENTO SMS DI MEZZANOTTE <---
			static uint8_t ultimo_giorno_sms = 99;
			if (sDate.Date != ultimo_giorno_sms) {
			    sms_inviati_oggi = 0;
			    ultimo_giorno_sms = sDate.Date;
			}
			// ---> FINE AZZERAMENTO SMS <---

	static uint8_t mnf_attivo_prec = 0;
	uint8_t is_mnf_time = 0;

	if (sys_cfg.mnf_abilitato == 1) {
		if (sys_cfg.mnf_ora_inizio < sys_cfg.mnf_ora_fine) {
			if (sTime.Hours >= sys_cfg.mnf_ora_inizio
					&& sTime.Hours < sys_cfg.mnf_ora_fine)
				is_mnf_time = 1;
		} else if (sys_cfg.mnf_ora_inizio > sys_cfg.mnf_ora_fine) {
			if (sTime.Hours >= sys_cfg.mnf_ora_inizio
					|| sTime.Hours < sys_cfg.mnf_ora_fine)
				is_mnf_time = 1;
		}
	}

	if (is_mnf_time == 1 && mnf_attivo_prec == 0) {
		for (int i = 0; i < 4; i++)
			mnf_min_A[i] = 99999.0f;
		for (int i = 0; i < 6; i++)
			mnf_min_D[i] = 99999.0f;
		mnf_min_math = 99999.0f;
		for (int i = 0; i < 32; i++)
			mnf_min_M[i] = 99999.0f;
	}

	if (is_mnf_time == 0 && mnf_attivo_prec == 1) {
		flag_invia_mnf = 1;
		richiesta_invio_dati = 1;
		HAL_UART_Transmit(&huart2,
				(uint8_t*) "\r\n[MNF] Fine Finestra Notturna! Travaso dati...\r\n",
				49, 100);
	}
	mnf_attivo_prec = is_mnf_time;

	uint32_t int_sec = sys_cfg.intervallo_campionamento_ms / 1000;
	if (int_sec == 0)
		int_sec = 60;
	if (is_mnf_time == 1 && sys_cfg.mnf_intervallo > 0)
		int_sec = sys_cfg.mnf_intervallo * 60;

	if (prossimo_log_epoch == 0)
			prossimo_log_epoch = (((adesso + 10) / int_sec) + 1) * int_sec;

	if (prossimo_invio_epoch == 0) {
		uint32_t tx_sec = sys_cfg.intervallo_invio_minuti * 60;
		if (tx_sec == 0)
			tx_sec = 3600;
		prossimo_invio_epoch = adesso + (tx_sec - (adesso % tx_sec));
	}

	uint32_t anticipo_sveglia = Calcola_Warmup_Massimo();
		if (fase_warmup == 0 && adesso >= (prossimo_log_epoch - anticipo_sveglia)) {
			fase_warmup = 1;
			for (int i = 0; i < 4; i++) sys_cfg.canali_A[i].primo_giro = 1;
			if (adesso >= prossimo_log_epoch) prossimo_log_epoch = adesso + 4;
		}

		// Ricalcola i PIN fisici SOLO allo scattare di ogni nuovo secondo (molto più sicuro)
		static uint32_t ultimo_adesso = 0;
		if (fase_warmup == 1 && adesso != ultimo_adesso) {
			ultimo_adesso = adesso;
			Applica_Stato_Sensori();
		}

	for (int i = 0; i < 6; i++) {
				if (richiesta_reset_tot[i] == 1) {
					current_log.totalizzatore[i] = 0;
					current_log.totalizzatore_neg[i] = 0;
					vecchi_impulsi_log[i] = 0;
					vecchi_impulsi_neg_log[i] = 0;
					ultimi_impulsi_stampati[i] = 0;
					ultimi_impulsi_neg_stampati[i] = 0;
					richiesta_reset_tot[i] = 0;

					richiesta_salvataggio_tot = 1; // <--- FORZA SALVATAGGIO IN FRAM IMMEDIATO

					char dbg[80];
					sprintf(dbg,
							"\r\n[SYS] Totalizzatore Canale D%d azzerato con successo!\r\n",
							i + 1);
					HAL_UART_Transmit(&huart2, (uint8_t*) dbg, strlen(dbg), 100);
				}
				if (richiesta_reset_math == 1) {
					current_log.math_tot = 0.0;
					richiesta_reset_math = 0;

					richiesta_salvataggio_tot = 1; // <--- FORZA SALVATAGGIO IN FRAM IMMEDIATO

					HAL_UART_Transmit(&huart2,
							(uint8_t*) "\r\n[SYS] Totalizzatore Netto (MATH/FLOW) azzerato!\r\n",
							46, 100);
				}
			}

	for (int i = 0; i < 6; i++) {
		if (sys_cfg.canali_D[i].modo == 1) {

			// 1. SNAPSHOT ATOMICO: Congela gli interrupt per 1 microsecondo
			// per leggere i contatori in totale sicurezza senza corruzione dati
			__disable_irq();
			uint64_t snap_tot = current_log.totalizzatore[i];
			uint64_t snap_tot_neg = current_log.totalizzatore_neg[i];
			__enable_irq();

			// Usa "snap_tot" al posto di "current_log.totalizzatore[i]" per tutti i calcoli!
			if (snap_tot != ultimi_impulsi_stampati[i]) {
				float peso =
						sys_cfg.canali_D[i].peso_impulso != 0 ?
								sys_cfg.canali_D[i].peso_impulso : 1.0f;
				uint64_t delta_ciclo = snap_tot - vecchi_impulsi_log[i];
				float volume_ciclo = (float) delta_ciclo * peso;
				float tot_assoluto = (float) snap_tot * peso
						* (sys_cfg.canali_D[i].molt_tot != 0 ?
								sys_cfg.canali_D[i].molt_tot : 1.0f);

				// 2. STATIC salva memoria Stack!
				static char dbg_fw[200];
				sprintf(dbg_fw,
						"[DEBUG D%d] IMPULSO AVANTI! : %.2f | Totalizzatore: %.3f\r\n",
						i + 1, volume_ciclo, tot_assoluto);
				HAL_UART_Transmit(&huart2, (uint8_t*) dbg_fw,
						strlen(dbg_fw), 100);
				ultimi_impulsi_stampati[i] = snap_tot;
			}

			if (snap_tot_neg != ultimi_impulsi_neg_stampati[i]) {
				float peso =
						sys_cfg.canali_D[i].peso_impulso != 0 ?
								sys_cfg.canali_D[i].peso_impulso : 1.0f;
				uint64_t delta_ciclo_neg = snap_tot_neg
						- vecchi_impulsi_neg_log[i];
				float volume_ciclo_neg = (float) delta_ciclo_neg * peso;
				float tot_assoluto_neg = (float) snap_tot_neg * peso
						* (sys_cfg.canali_D[i].molt_tot != 0 ?
								sys_cfg.canali_D[i].molt_tot : 1.0f);

				// 2. STATIC salva memoria Stack!
				static char dbg_bw[200];
				sprintf(dbg_bw,
						"[DEBUG D%d] IMPULSO INDIETRO! : %.2f | Tot. Negativo: %.3f\r\n",
						i + 1, volume_ciclo_neg, tot_assoluto_neg);
				HAL_UART_Transmit(&huart2, (uint8_t*) dbg_bw,
						strlen(dbg_bw), 100);
				ultimi_impulsi_neg_stampati[i] = snap_tot_neg;
			}
		}
	}

	if (fase_warmup == 1 && adesso >= prossimo_log_epoch) {

		Debug_Step("1. Inizio calcolo portate digitali");

		//uint32_t delta_t_sec = prossimo_log_epoch - vecchio_tempo_log;
		uint32_t delta_t_sec = adesso - vecchio_tempo_log;
		if (vecchio_tempo_log != 0 && delta_t_sec > 0) {
			for (int i = 0; i < 6; i++) {
				if (sys_cfg.canali_D[i].modo == 1) {

					// Snapshot Atomico anche qui!
					__disable_irq();
					uint64_t snap_tot_log = current_log.totalizzatore[i];
					uint64_t snap_tot_neg_log =
							current_log.totalizzatore_neg[i];
					__enable_irq();

					uint64_t delta_impulsi = snap_tot_log
							- vecchi_impulsi_log[i];
					uint64_t delta_impulsi_neg = snap_tot_neg_log
							- vecchi_impulsi_neg_log[i];

					float peso =
							sys_cfg.canali_D[i].peso_impulso != 0 ?
									sys_cfg.canali_D[i].peso_impulso : 1.0f;

					float volume_parziale = (float) delta_impulsi * peso;
					float volume_parziale_neg = (float) delta_impulsi_neg
							* peso;

					float divisore_tempo;
					if (sys_cfg.canali_D[i].unita_tempo == 1)
						divisore_tempo = (float) delta_t_sec / 60.0f;
					else if (sys_cfg.canali_D[i].unita_tempo == 2)
						divisore_tempo = (float) delta_t_sec / 3600.0f;
					else
						divisore_tempo = (float) delta_t_sec;

					current_log.portata[i] = volume_parziale
							/ divisore_tempo;
					current_log.portata_neg[i] = volume_parziale_neg
							/ divisore_tempo;

					// STATIC e ALLARGATO a 250!
					static char dbg_log[250];
					sprintf(dbg_log,
							"\r\n[LOG D%d] SCADUTO! Salvo -> Portata: %.2f | Portata INV: %.2f | Tot: %lu | Tot INV: %lu\r\n",
							i + 1, current_log.portata[i],
							current_log.portata_neg[i],
							(uint32_t) snap_tot_log,
							(uint32_t) snap_tot_neg_log);
					HAL_UART_Transmit(&huart2, (uint8_t*) dbg_log,
							strlen(dbg_log), 100);
				} else {
					current_log.portata[i] = 0.0f;
					current_log.portata_neg[i] = 0.0f;
				}
			}
		}



		Debug_Step("3. Avvio Motore Matematico");

								if (sys_cfg.math_en == 1 || sys_cfg.av_en == 1 || sys_cfg.av_en == 2) {

									// ---> INIZIO INNESTO AREA-VELOCITA E STRAMAZZI <---
																if (sys_cfg.av_en == 1 || sys_cfg.av_en == 2) {
														// Il calcolo live è già fatto in RAM. Salviamo solo il totalizzatore allo scadere del log.
														if (vecchio_tempo_log != 0 && delta_t_sec > 0) {
															richiesta_salvataggio_tot = 1;
														}
													} else {
													// ---> FINE INNESTO <---

							double volume_p = 0.0;
							double volume_n = 0.0;
							float portata_p = 0.0f;
							float portata_n = 0.0f;
							// --- INNESTO CANALI ANALOGICI NEL MOTORE MATEMATICO ---
												for (int i = 0; i < 4; i++) {
													if (sys_cfg.canali_A[i].enabled) {
														float portata_ai = current_log.analogici[i];
														if (portata_ai < 0.0f) portata_ai = 0.0f; // Evita portate negative spurie

														double vol_ai = 0.0;
														if (vecchio_tempo_log != 0 && delta_t_sec > 0) {
															// Ipotizziamo che l'analogico sia scalato in m3/h
															vol_ai = (double)portata_ai * ((double)delta_t_sec / 3600.0);
														}

														if (sys_cfg.math_mask_p & (1ULL << i)) {
															portata_p += portata_ai;
															volume_p += vol_ai;
														}
														if (sys_cfg.math_mask_n & (1ULL << i)) {
															portata_n += portata_ai;
															volume_n += vol_ai;
														}
													}
												}

							for (int i = 0; i < 6; i++) {
								if (sys_cfg.canali_D[i].modo == 1) {
									float peso = sys_cfg.canali_D[i].peso_impulso != 0 ? sys_cfg.canali_D[i].peso_impulso : 1.0f;
									float molt = sys_cfg.canali_D[i].molt_tot != 0 ? sys_cfg.canali_D[i].molt_tot : 1.0f;

									uint64_t delta_pos = current_log.totalizzatore[i] - vecchi_impulsi_log[i];
									uint64_t delta_neg = current_log.totalizzatore_neg[i] - vecchi_impulsi_neg_log[i];

									double vol_p = (double) delta_pos * (double) peso * (double) molt;
									double vol_n = (double) delta_neg * (double) peso * (double) molt;

									double vol_netto = vol_p - vol_n;
									float portata_netta = current_log.portata[i] - current_log.portata_neg[i];

									if (sys_cfg.math_mask_p & (1ULL << (i + 4))) {
																				portata_p += portata_netta;
																				volume_p += vol_netto;
																			}
																			if (sys_cfg.math_mask_n & (1ULL << (i + 4))) {
																				portata_n += portata_netta;
																				volume_n += vol_netto;
																			}
								}
							}

							// --- GESTIONE MODBUS TOTALIZZATORI DIFFERENZIALI ---
							for (int i = 0; i < 32; i++) {
								if (sys_cfg.canali_M[i].enabled) {
									float delta_m = 0.0f;
									if (vecchio_tempo_log != 0 && delta_t_sec > 0) {
										delta_m = current_log.modbus[i] - vecchi_valori_modbus[i];
										// Protezione anti-rollover o reset del contatore Modbus esterno
										if (delta_m < 0.0f) delta_m = 0.0f;
									}

									// Calcola la portata media dedotta dal volume diviso i secondi
									float portata_media_m = 0.0f;
									if (delta_t_sec > 0) portata_media_m = delta_m / (float) delta_t_sec;

									if (sys_cfg.math_mask_p & (1ULL << (i + 10))) {
																				portata_p += portata_media_m;
																				volume_p += (double) delta_m;
																			}
																			if (sys_cfg.math_mask_n & (1ULL << (i + 10))) {
																				portata_n += portata_media_m;
																				volume_n += (double) delta_m;
																			}
								}
							}

							current_log.math_portata = portata_p - portata_n;
							current_log.math_tot += (volume_p - volume_n);
							richiesta_salvataggio_tot = 1;
						} // <--- CHIUSURA ELSE AREA-VELOCITA

						// --- LOGICA ALLARME PICCO ADATTIVO ---
						if (sys_cfg.picco_abilitato == 1 && sys_cfg.picco_campioni > 0) {
							uint8_t target_campioni = sys_cfg.picco_campioni;
							if (target_campioni > MAX_CAMPIONI_PICCO)
								target_campioni = MAX_CAMPIONI_PICCO;

							if (campioni_raccolti_math >= target_campioni) {
								float somma = 0.0f;
								for (int i = 0; i < target_campioni; i++) {
									somma += storico_math[i];
								}
								float media_storica = somma / target_campioni;

								if (media_storica > 0.5f) {
									float deviazione = ((current_log.math_portata - media_storica) / media_storica) * 100.0f;

									if (deviazione > sys_cfg.picco_soglia) {
										if (allarme_picco_attivo == 0) {
											allarme_picco_attivo = 1;
											char dbg_al[128];
											sprintf(dbg_al, "\r\n[ALLARME] PICCO ANOMALO RILEVATO! Portata: %.2f (Media storica: %.2f, Dev: +%.0f%%)\r\n", current_log.math_portata, media_storica, deviazione);
											HAL_UART_Transmit(&huart2, (uint8_t*) dbg_al, strlen(dbg_al), 100);
										}
									} else {
										allarme_picco_attivo = 0;
									}
								}
							}

							storico_math[indice_storico_math] = current_log.math_portata;
							indice_storico_math++;
							if (indice_storico_math >= target_campioni)
								indice_storico_math = 0;

							if (campioni_raccolti_math < target_campioni)
								campioni_raccolti_math++;
						}
						// -------------------------------------
					} // <--- CHIUSURA IF MATH_EN

		Debug_Step("4. Elaborazione MNF Notturno");

		if (is_mnf_time == 1) {
			for (int i = 0; i < 4; i++) {
				if (sys_cfg.canali_A[i].enabled
						&& sys_cfg.mnf_mask_A[i] == 1
						&& current_log.analogici[i] >= 0.0f
						&& current_log.analogici[i] < mnf_min_A[i]) {
					mnf_min_A[i] = current_log.analogici[i];
				}
			}
			for (int i = 0; i < 6; i++) {
				if (sys_cfg.canali_D[i].modo == 1
						&& sys_cfg.mnf_mask_D[i] == 1
						&& current_log.portata[i] >= 0.0f
						&& current_log.portata[i] < mnf_min_D[i]) {
					mnf_min_D[i] = current_log.portata[i];
				}
			}
			if ((sys_cfg.math_en == 1 || sys_cfg.av_en == 1 || sys_cfg.av_en == 2) && sys_cfg.mnf_mask_math == 1
					&& current_log.math_portata >= 0.0f
					&& current_log.math_portata < mnf_min_math) {
				mnf_min_math = current_log.math_portata;
			}
			for (int i = 0; i < 32; i++) {
				if (sys_cfg.canali_M[i].enabled
						&& sys_cfg.mnf_mask_M[i] == 1
						&& current_log.modbus[i] >= 0.0f
						&& current_log.modbus[i] < mnf_min_M[i]) {
					mnf_min_M[i] = current_log.modbus[i];
				}
			}
		}

		for (int i = 0; i < 6; i++) {
			vecchi_impulsi_log[i] = current_log.totalizzatore[i];
			vecchi_impulsi_neg_log[i] = current_log.totalizzatore_neg[i];
		}
		for (int i = 0; i < 32; i++) {
			vecchi_valori_modbus[i] = current_log.modbus[i];
		}

		vecchio_tempo_log = prossimo_log_epoch;

		Debug_Step("5. Salvo record in FRAM");

		Log_To_FRAM();

		Debug_Step("6. Controllo Allarmi SMS");

					//static uint8_t stato_allarme[3] = { 0, 0, 0 };
					if (sys_cfg.abilita_sms == 1) {
					    for (int i = 0; i < 3; i++) {
					        if (sys_cfg.al_ch[i] > 0 && sys_cfg.telefono_1[0] == '+') {
					            float val_da_controllare = 0.0f;
					            uint8_t is_alarm = 0;
					            int ch = sys_cfg.al_ch[i];

					            // Estrazione Valore (FIX Modbus espanso a 32 nodi)
					            if (ch >= 1 && ch <= 4) val_da_controllare = current_log.analogici[ch - 1];
					            else if (ch >= 5 && ch <= 10) val_da_controllare = current_log.portata[ch - 5] - current_log.portata_neg[ch - 5];
					            else if (ch == 11) val_da_controllare = current_log.math_portata;
					            else if (ch >= 12 && ch <= 43) val_da_controllare = current_log.modbus[ch - 12];

					            // Valutazione Soglia
					            if (sys_cfg.al_segno[i] == 1 && val_da_controllare > sys_cfg.al_valore[i]) is_alarm = 1;
					            if (sys_cfg.al_segno[i] == 0 && val_da_controllare < sys_cfg.al_valore[i]) is_alarm = 1;
					            if (sys_cfg.al_segno[i] == 2 && val_da_controllare >= 1.0f) is_alarm = 1;
					            if (sys_cfg.al_segno[i] == 3 && val_da_controllare < 1.0f) is_alarm = 1;

					            // Limite blindato da 1 a 100 (default 10)
					            uint8_t limite = (sys_cfg.sms_max_giorno < 1) ? 10 : ((sys_cfg.sms_max_giorno > 100) ? 100 : sys_cfg.sms_max_giorno);

					            // Logica Anti-Pendolamento
					            if (is_alarm) {
					                sms_count_off[i] = 0; // Azzera i campioni di rientro
					                if (sms_count_on[i] < sys_cfg.al_campioni_on[i]) sms_count_on[i]++;

					                // Scatto Allarme!
					                if (sms_count_on[i] >= sys_cfg.al_campioni_on[i] && stato_allarme[i] == 0) {
					                    stato_allarme[i] = 1;

					                    if (sms_inviati_oggi < limite) {
					                        if (richiesta_invio_sms == 0) {
					                            richiesta_invio_sms = 1;
					                            indice_allarme_scattato = i;
					                            valore_allarme_scattato = val_da_controllare;
					                            sms_phone_idx = 0;
					                            sms_inviati_oggi++; // Incrementa limite giornaliero

					                            char dbg_al[128];
					                            sprintf(dbg_al, "\r\n[SMS] ALLARME %d ATTIVO! (Val: %.2f) Inviati oggi: %d/%d\r\n", i + 1, val_da_controllare, sms_inviati_oggi, limite);
					                            HAL_UART_Transmit(&huart2, (uint8_t*) dbg_al, strlen(dbg_al), 100);
					                        }
					                    } else {
					                        HAL_UART_Transmit(&huart2, (uint8_t*) "\r\n[SMS] Allarme scattato ma LIMITE GIORNALIERO RAGGIUNTO. Ignoro.\r\n", 67, 100);
					                    }
					                }
					            } else {
					                sms_count_on[i] = 0; // Azzera i campioni di scatto
					                if (sms_count_off[i] < sys_cfg.al_campioni_off[i]) sms_count_off[i]++;

					                // Rientro Allarme!
					                if (sms_count_off[i] >= sys_cfg.al_campioni_off[i] && stato_allarme[i] == 1) {
					                    stato_allarme[i] = 0; // Riarmo

					                    if (sms_inviati_oggi < limite) {
					                        if (richiesta_invio_sms == 0) {
					                            richiesta_invio_sms = 1;
					                            indice_allarme_scattato = i + 10; // Offset +10 per far capire al modem che è un Rientro
					                            valore_allarme_scattato = val_da_controllare;
					                            sms_phone_idx = 0;
					                            sms_inviati_oggi++;
					                        }
					                    }
					                    char dbg_al[128];
					                    sprintf(dbg_al, "\r\n[SMS] Allarme %d Rientrato stabilmente.\r\n", i + 1);
					                    HAL_UART_Transmit(&huart2, (uint8_t*) dbg_al, strlen(dbg_al), 100);
					                }
					            }
					        }
					    }
					}
		// -----------------------------------

					Debug_Step("7. Ciclo concluso. Resetto flag.");
										fase_warmup = 0;
										prossimo_log_epoch = (((adesso + 10) / int_sec) + 1) * int_sec;

				} // <--- PARENTESI SPOSTATA QUI: Chiude il blocco del salvataggio!

				// ==========================================================
				// MOTORE DI LETARGO CONTINUO
				// Ora il sistema verifica se può dormire in ogni momento,
				// non solo una volta al minuto!
				// ==========================================================
				if (esp_abilitato == 0 && sys_cfg.modo_lavoro == 0 && fase_warmup == 0
						&& mdm_task_active == 0 && richiesta_invio_dati == 0
						&& richiesta_invio_sms == 0 && richiesta_csq == 0) {
					Entra_In_Letargo();
				}

				if (adesso >= prossimo_invio_epoch) {
				uint32_t tx_sec = sys_cfg.intervallo_invio_minuti * 60;
				if (tx_sec == 0)
					tx_sec = 3600;
				prossimo_invio_epoch = ((adesso / tx_sec) + 1) * tx_sec;

				if (sys_cfg.intervallo_invio_minuti > 0) {
					HAL_UART_Transmit(&huart2,
							(uint8_t*) "\r\n[SYS] Trigger di invio raggiunto! Accendo hardware e attendo 2 sec...\r\n", 74, 100);

					// 1. Ordine fittizio per accendere TPS e partitori batteria
					richiesta_invio_dati = 1;
					Applica_Power_Management();
					Applica_Stato_Sensori();

					// 2. Pausa di 2 secondi esatti (accarezzando il Watchdog per non farlo abbaiare)
					for (int w = 0; w < 20; w++) {
						HAL_Delay(100);
						HAL_IWDG_Refresh(&hiwdg);
					}

					// 3. Verifica delle batterie ORA che il condensatore e' carico
					current_log.vbat_main = Leggi_Batteria_Principale();
					current_log.vbat_int = Leggi_Batteria_Interna();
					float v_tx = Batteria_Esterna_Presente() ? current_log.vbat_main : current_log.vbat_int;
					char msg_bat[80];
					sprintf(msg_bat, "[SYS] Batterie -> EXT: %.2fV | INT: %.2fV\r\n", current_log.vbat_main, current_log.vbat_int);
					HAL_UART_Transmit(&huart2, (uint8_t*)msg_bat, strlen(msg_bat), 100);

					// 4. Se la batteria attiva e' insufficiente, annulliamo tutto
											if (v_tx > 1.0f && v_tx < 3.0f) {
												HAL_UART_Transmit(&huart2, (uint8_t*)"[SYS] BATTERIA INSUFFICIENTE! Annullamento invio per prevenire blocchi.\r\n", 73, 100);
												richiesta_invio_dati = 0; // ANNULLA IL VOLO!
												// Al prossimo giro spegnerà di nuovo tutto tornando a nanna da sola
											} else {
												HAL_UART_Transmit(&huart2, (uint8_t*)"[SYS] Batteria OK. Procedo con il travaso dati...\r\n", 52, 100);
												Scarica_FRAM_Su_Flash();

												// INVIO CONFIGURAZIONE SOLO UNA VOLTA AL GIORNO AL CAMBIO DATA
																								static uint8_t ultimo_giorno_report = 99;
																								// SCUDO: Accetta il cambio data SOLO se il giorno è valido (da 1 a 31)
																								if (sDate.Date > 0 && sDate.Date != ultimo_giorno_report) {
																									flag_invia_report = 1;
																									ultimo_giorno_report = sDate.Date;
																								}

												// richiesta_invio_dati = 1 e' gia' attivo, il modem partira' al prossimo giro di loop!
											}
										}
									}

	uint8_t stato_pin_modo2 = 0;
	for (int i = 0; i < 6; i++) {
		if (sys_cfg.canali_D[i].modo == 2) {
			// Pin aggiornati correttamente: PD9 -> PD14
			uint16_t p = (i == 0) ? GPIO_PIN_9 : (i == 1) ? GPIO_PIN_10 :
							(i == 2) ? GPIO_PIN_11 :
							(i == 3) ? GPIO_PIN_12 :
							(i == 4) ? GPIO_PIN_13 : GPIO_PIN_14;
			if (HAL_GPIO_ReadPin(GPIOD, p))
				stato_pin_modo2 |= (1 << i);
		}
	}
	current_log.digital_state = stato_pin_modo2;

	static uint8_t vecchio_stato_pin_modo2 = 0xFF;
	if (esp_abilitato && stato_pin_modo2 != vecchio_stato_pin_modo2) {
		for (int i = 0; i < 6; i++) {
			if (sys_cfg.canali_D[i].modo == 2) {
				uint8_t bit_now = (stato_pin_modo2 & (1 << i));
				uint8_t bit_old = (vecchio_stato_pin_modo2 & (1 << i));
				if (vecchio_stato_pin_modo2 == 0xFF || bit_now != bit_old) {
					char m[32];
					sprintf(m, "VAL:D%d,%s\n", i + 1, bit_now ? "1" : "0");
					HAL_UART_Transmit(&huart3, (uint8_t*) m, strlen(m),
							100);
				}
			}
		}
		vecchio_stato_pin_modo2 = stato_pin_modo2;
	}

	static uint32_t timer_invio_esp = 0;
			static uint32_t last_math_live_calc = 0; // <--- NUOVO

					if (HAL_GetTick() - timer_invio_esp > 250) {
						timer_invio_esp = HAL_GetTick();

						// --- INNESTO INTEGRAZIONE REAL-TIME STRAMAZZI ---
						uint32_t now_tk = HAL_GetTick();
						if (last_math_live_calc == 0) last_math_live_calc = now_tk;
						uint32_t dt_ms = now_tk - last_math_live_calc;

						if (dt_ms >= 500) { // Integra fisicamente ogni mezzo secondo
							last_math_live_calc = now_tk;
							if (sys_cfg.av_en == 1 || sys_cfg.av_en == 2) {
								current_log.math_portata = Calcola_Area_Velocita();

								double q = current_log.math_portata;
								if (sys_cfg.av_unit == 0) q /= 3600.0; // da m3/h a m3/s
								else if (sys_cfg.av_unit == 2) q /= 1000.0; // da l/s a m3/s

								double vol_m3 = q * ((double)dt_ms / 1000.0);

								if (sys_cfg.av_tot_unit == 1) {
									current_log.math_tot += (vol_m3 * 1000.0); // Somma in Litri
								} else {
									current_log.math_tot += vol_m3; // Somma in Metri Cubi
								}
							}
						}
						// ------------------------------------------------

						// --- LETTURA BATTERIE E SCUDO ANTI-ZOMBIE ---
						current_log.vbat_main = Leggi_Batteria_Principale();
						current_log.vbat_int = Leggi_Batteria_Interna();
						current_log.vbat = Leggi_Batteria_RTC();

						// Controlla la batteria attiva (esterna se presente, altrimenti interna)
						float v_attiva = Batteria_Esterna_Presente() ? current_log.vbat_main : current_log.vbat_int;
						if (v_attiva > 1.0f && v_attiva < 3.0f && (HAL_GetTick() - timer_spegnimento_esp) > 3000) {
								if (esp_abilitato == 1) {
									HAL_UART_Transmit(&huart2, (uint8_t*)"\r\n[SYS] BATTERIA SCARICA! Spegnimento Forzato ESP32.\r\n", 54, 100);
									esp_abilitato = 0;
								}
								if (mdm_task_active == 1 || richiesta_invio_dati == 1) {
																		HAL_UART_Transmit(&huart2, (uint8_t*)"\r\n[SYS] Calo batteria sotto sforzo (Ignorato per non interrompere).\r\n", 70, 100);

									}
							}
							// --------------------------------------------
		HAL_IWDG_Refresh(&hiwdg);
		timer_invio_esp = HAL_GetTick();

		if (esp_abilitato || fase_warmup == 1) {
					for (int i = 0; i < 4; i++) {
						if (sys_cfg.canali_A[i].enabled) {

							// ---> WARMUP A CASCATA: GUARDO IL PIN FISICO! <---
												uint16_t pin_pwr = (i==0) ? PE4_AIN1_PWR_Pin : (i==1) ? PE5_AIN2_PWR_Pin : (i==2) ? PE6_AIN3_PWR_Pin : PE7_AN4_PWR_Pin;
												if (HAL_GPIO_ReadPin(GPIOE, pin_pwr) == GPIO_PIN_RESET) continue; // Manca la corrente, non è ancora il suo turno!

												if (sys_cfg.canali_A[i].primo_giro == 1) {
													char dbg_wrmp[128];
													sprintf(dbg_wrmp, "\r\n[SYS] AIN%d ACCESO! (Mancano %d sec al Log...)\r\n", i + 1, sys_cfg.canali_A[i].warmup_sec);
													HAL_UART_Transmit(&huart2, (uint8_t*) dbg_wrmp, strlen(dbg_wrmp), 100);
													if (sys_cfg.trace_mode == 1) HAL_UART_Transmit(&huart3, (uint8_t*) dbg_wrmp, strlen(dbg_wrmp), 100);
												}
												// ---> FINE WARMUP <---



								ADC_ChannelConfTypeDef sConfig = { 0 };
					if (i == 0)
						sConfig.Channel = ADC_CHANNEL_10;
					else if (i == 1)
						sConfig.Channel = ADC_CHANNEL_11;
					else if (i == 2)
						sConfig.Channel = ADC_CHANNEL_12;
					else
						sConfig.Channel = ADC_CHANNEL_13;
					sConfig.Rank = 1;
					sConfig.SamplingTime = ADC_SAMPLETIME_480CYCLES;
					HAL_ADC_ConfigChannel(&hadc1, &sConfig);

					uint32_t adc_sum = 0;
					for (int j = 0; j < 100; j++) {
						HAL_ADC_Start(&hadc1);
						if (HAL_ADC_PollForConversion(&hadc1, 1)
								== HAL_OK) {
							adc_sum += HAL_ADC_GetValue(&hadc1);
						}
						// Piccolissima pausa per non leggere tutto nello stesso microsecondo
						for (volatile int nop = 0; nop < 500; nop++)
							;
					}
					HAL_ADC_Stop(&hadc1);

					float v_pin = ((float) adc_sum / 100.0f * 2.522f) / 4095.0f;

					// 1. Calcolo matematico puro basato sull'elettronica (esce in mA o Volt, SCUDO APPLICATO)
											float raw = (sys_cfg.canali_A[i].tipo == 0) ? calcolaCorrenteReale(v_pin) : calcolaTensioneReale(v_pin);

											float ampiezza = sys_cfg.canali_A[i].fondo_scala - sys_cfg.canali_A[i].offset;
											float min_raw = (sys_cfg.canali_A[i].tipo == 0) ? 4.0f : 0.0f;
											float div = (sys_cfg.canali_A[i].tipo == 0) ? 16.0f : 10.0f;

											// 2. Calcolo del valore ingegneristico puro
											float lettura_istante = (((raw - min_raw) / div * ampiezza) + sys_cfg.canali_A[i].offset) + sys_cfg.canali_A[i].offset_lettura;

											// 3. CALIBRAZIONE SERVICE (Esattamente come la batteria): Agisce sul risultato visivo finale!
											lettura_istante = (lettura_istante * sys_cfg.cal_gain[i]) + sys_cfg.cal_offset[i];

											// --- FILTRO PASSA-BASSO (STABILIZZATORE) ---
											if (sys_cfg.canali_A[i].primo_giro == 1) {
												current_log.analogici[i] = lettura_istante; // Al primo avvio prende il valore subito
												sys_cfg.canali_A[i].primo_giro = 0;
											} else {
												// Filtro EMA: 30% valore vecchio (stabilità minima), 70% valore nuovo (reattività immediata)
												current_log.analogici[i] = (current_log.analogici[i]
														* 0.3f) + (lettura_istante * 0.7f);
											}
				}
			}
			// ==========================================================
		}

		if (esp_abilitato) {
			for (int i = 0; i < 4; i++) {
				if (sys_cfg.canali_A[i].enabled) {
					char m[32];
					sprintf(m, "VAL:A%d,%.3f\n", i + 1,
							current_log.analogici[i]);
					HAL_UART_Transmit(&huart3, (uint8_t*) m, strlen(m),
							100);
				}
			}

			for (int i = 0; i < 6; i++) {
				if (sys_cfg.canali_D[i].modo == 1) {
					float peso =
							sys_cfg.canali_D[i].peso_impulso != 0 ?
									sys_cfg.canali_D[i].peso_impulso : 1.0f;
					float molt =
							sys_cfg.canali_D[i].molt_tot != 0 ?
									sys_cfg.canali_D[i].molt_tot : 1.0f;

					double tot_scalato =
							(double) current_log.totalizzatore[i]
									* (double) peso * (double) molt;
					double tot_neg_scalato =
							(double) current_log.totalizzatore_neg[i]
									* (double) peso * (double) molt;

					uint64_t delta_impulsi = current_log.totalizzatore[i]
							- vecchi_impulsi_log[i];
					uint64_t delta_impulsi_neg =
							current_log.totalizzatore_neg[i]
									- vecchi_impulsi_neg_log[i];

					float volume_parziale = (float) delta_impulsi * peso;
					float volume_parziale_neg = (float) delta_impulsi_neg
							* peso;

					float divisore_tempo;
					if (sys_cfg.canali_D[i].unita_tempo == 1)
						divisore_tempo = (float) int_sec / 60.0f;
					else if (sys_cfg.canali_D[i].unita_tempo == 2)
						divisore_tempo = (float) int_sec / 3600.0f;
					else
						divisore_tempo = (float) int_sec;

					float portata_live = volume_parziale / divisore_tempo;
					float portata_live_neg = volume_parziale_neg
							/ divisore_tempo;

					float portata_netta = portata_live - portata_live_neg;

					char m[128];
					sprintf(m, "VAL:D%d,%.3f\n", i + 1, portata_netta);
					HAL_UART_Transmit(&huart3, (uint8_t*) m, strlen(m),
							100);

					sprintf(m, "VAL:P%d,%.3f\n", i + 1, tot_scalato);
					HAL_UART_Transmit(&huart3, (uint8_t*) m, strlen(m),
							100);
					sprintf(m, "VAL:PN%d,%.3f\n", i + 1, tot_neg_scalato);
					HAL_UART_Transmit(&huart3, (uint8_t*) m, strlen(m),
							100);
				}
				// --- AGGIUNTA PER IL MODO 2 (Stato ON/OFF Continuo) ---
				else if (sys_cfg.canali_D[i].modo == 2) {
					char m[32];
					// Seleziona il bit giusto dal byte degli stati
					uint8_t stato =
							(current_log.digital_state & (1 << i)) ? 1 : 0;
					sprintf(m, "VAL:D%d,%d\n", i + 1, stato);
					HAL_UART_Transmit(&huart3, (uint8_t*) m, strlen(m),
							100);
				}
			}

			if (sys_cfg.math_en == 1 || sys_cfg.av_en == 1 || sys_cfg.av_en == 2) {

			    // ---> INIZIO INNESTO AREA-VELOCITA E STRAMAZZI <---
								if (sys_cfg.av_en == 1 || sys_cfg.av_en == 2) {
									current_log.math_portata = Calcola_Area_Velocita();
								}
								// -------------------------------------------------

								char m[128]; // Allargato a 128
								sprintf(m, "VAL:MATH,%.3f,%.3f\n", current_log.math_portata,
										current_log.math_tot);
								HAL_UART_Transmit(&huart3, (uint8_t*) m, strlen(m), 100);
							}

			for (int i = 0; i < 32; i++) {
								if (sys_cfg.canali_M[i].enabled) {
									char m[64]; // Aumentato per farci stare la stringa lunga
									if (current_log.modbus[i] <= -9990.0f) {
										sprintf(m, "VAL:M%d,TIMEOUT ERROR\n", i + 1);
									} else {
										sprintf(m, "VAL:M%d,%.3f\n", i + 1, current_log.modbus[i]);
									}
									HAL_UART_Transmit(&huart3, (uint8_t*) m, strlen(m), 100);
								}
							}

			char time_msg[80];
			if (sDate.Year < 24)
				sprintf(time_msg, "VAL:TIME,ERROR\n");
			else
				sprintf(time_msg,
						"VAL:TIME,20%02d/%02d/%02d %02d:%02d:%02d\n",
						sDate.Year, sDate.Month, sDate.Date, sTime.Hours,
						sTime.Minutes, sTime.Seconds);
			HAL_UART_Transmit(&huart3, (uint8_t*) time_msg,
								strlen(time_msg), 100);
			// --- INVIO BATTERIE LIVE AL WEBSERVER ---
							char bat_msg[64];
							sprintf(bat_msg, "VAL:VMAIN,%.3f\n", current_log.vbat_main);
							HAL_UART_Transmit(&huart3, (uint8_t*) bat_msg, strlen(bat_msg), 100);
							sprintf(bat_msg, "VAL:VINT,%.3f\n", current_log.vbat_int);
							HAL_UART_Transmit(&huart3, (uint8_t*) bat_msg, strlen(bat_msg), 100);
							sprintf(bat_msg, "VAL:VRTC,%.2f\n", current_log.vbat);
							HAL_UART_Transmit(&huart3, (uint8_t*) bat_msg, strlen(bat_msg), 100);
							// ----------------------------------------

					}
				}
			} // <--- QUESTA CHIUDE LA FUNZIONE Esegui_Core_Tasks



/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
	SCB->VTOR = 0x08010000;
	for (int i = 0; i < 8; i++) {
		NVIC->ICER[i] = 0xFFFFFFFF;
		NVIC->ICPR[i] = 0xFFFFFFFF;
	}
	__enable_irq();
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_UART4_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_TIM3_Init();
  MX_RTC_Init();
  MX_USART6_UART_Init();
  MX_IWDG_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

	Debug_Step("1. Hardware Init OK");

	// --- LETTURA SCATOLA NERA RESET ---
	if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)) {
		HAL_UART_Transmit(&huart2,
				(uint8_t*) "\r\n[SYS] CAUSA RESET: Watchdog! Il codice si era incantato.\r\n",
				60, 100);
	} else if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST)) {
		HAL_UART_Transmit(&huart2,
				(uint8_t*) "\r\n[SYS] CAUSA RESET: Reset Software (FOTA o Comando Web).\r\n",
				59, 100);
	} else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST)) {
		HAL_UART_Transmit(&huart2,
				(uint8_t*) "\r\n[SYS] CAUSA RESET: Mancanza di Corrente o Calo Tensione!\r\n",
				60, 100);
	} else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST)) {
		HAL_UART_Transmit(&huart2,
				(uint8_t*) "\r\n[SYS] CAUSA RESET: Tasto Fisico o Disturbo su Pin NRST!\r\n",
				59, 100);
	}
	__HAL_RCC_CLEAR_RESET_FLAGS(); // Cancella la memoria per il prossimo reset
	// ----------------------------------

	// =====================================================================
		// --- LETTURA FINGERPRINT E SERIALE INDELEBILE IN FRAM (V2) ---
		// Spostato a 0x0900 (zona sicurissima, lontana dalla configurazione!)
		// =====================================================================
	HAL_I2C_Mem_Read(&hi2c1, FRAM_ADDR, 0x0900, I2C_MEMADD_SIZE_16BIT, (uint8_t*)serial_number, 16, 100);

		// Se la stringa in FRAM non inizia con un numero, la scheda è vergine di fabbrica!
		if (serial_number[0] < '0' || serial_number[0] > '9') {

			uint32_t uid1 = *(uint32_t*) 0x1FFF7A10;
			uint32_t uid2 = *(uint32_t*) 0x1FFF7A14;
			uint32_t uid3 = *(uint32_t*) 0x1FFF7A18;
			uint32_t stm32_uid = uid1 ^ uid2 ^ uid3;
			uint32_t uid_6 = stm32_uid % 1000000;

			char months[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
			char comp_date[] = __DATE__;
			int build_year = atoi(&comp_date[7]) % 100;
			int build_month = 0;
			for(int i=0; i<12; i++) {
				if(strncmp(comp_date, &months[i*3], 3) == 0) { build_month = i+1; break; }
			}

			// Genera SOLO I NUMERI (Es. 2608123456)
			sprintf(serial_number, "%02d%02d%06lu", build_year, build_month, uid_6);

			HAL_I2C_Mem_Write(&hi2c1, FRAM_ADDR, 0x0900, I2C_MEMADD_SIZE_16BIT, (uint8_t*)serial_number, 16, 100);
			HAL_Delay(10);
		}

		sprintf(device_label, "datanello_%s", serial_number);

		char dbg_uid[200];
		sprintf(dbg_uid,
				"\r\n=================================\r\n[SYS] SERIALE MACCHINA: %s\r\n[SYS] NOME UBIDOTS: %s\r\n=================================\r\n",
				serial_number, device_label);
		HAL_UART_Transmit(&huart2, (uint8_t*) dbg_uid, strlen(dbg_uid), 100);
		// =====================================================================

		Check_First_Boot(); // <--- Assicurati che questa chiamata resti qui sotto!

	huart4.Init.BaudRate = 115200;
	if (HAL_UART_Init(&huart4) != HAL_OK)
		Error_Handler();

	HAL_Delay(500);
	HAL_UART_Transmit(&huart2,
			(uint8_t*) "\r\n[SYS] DATANELLO PRO START (v2.3)...\r\n", 41, 100);

	// =========================================================================
		// INIZIO NUOVO CODICE INSERITO: Accensione alimentazione memorie
		// =========================================================================
		if (Batteria_Esterna_Presente()) {
			HAL_GPIO_WritePin(GPIOB, PB12_MODEM_EN_Pin, GPIO_PIN_SET); // Abilita AP64500SP-13
			HAL_Delay(20);
		}
		HAL_GPIO_WritePin(GPIOE, PE0_TPS_EN_Pin, GPIO_PIN_SET); // Accende il TPS63020
		HAL_GPIO_WritePin(GPIOE, PE3_ESP_PWR_Pin, GPIO_PIN_SET); //  Chiude U38 e accende SUBITO l'ESP32!
		HAL_Delay(500); // Diamo 500ms alle tensioni per stabilizzarsi
		// =========================================================================

	W25Q_PrendiBus();           // Collega i pin PA5, PA6, PA7 all'hardware SPI!

	Check_Capacita_Flash();

	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
	W25Q_RilasciaBus();

	// --- TRAPPOLA FRAM RISOLTA (ANTI-BLOCCO) ---
	uint8_t tentativi_fram = 0;
	while (HAL_I2C_IsDeviceReady(&hi2c1, FRAM_ADDR, 3, 100) != HAL_OK) {
		HAL_IWDG_Refresh(&hiwdg); // Accarezza il Watchdog per non farlo abbaiare
		HAL_Delay(10);
		tentativi_fram++;
		if (tentativi_fram > 50) {
			err_fram = 1;
			HAL_UART_Transmit(&huart2,
					(uint8_t*) "\r\n[SYS] ERRORE: FRAM NON TROVATA! Vado avanti lo stesso...\r\n",
					60, 100);
			break; // Dopo mezzo secondo rinuncia e libera la CPU!
		}

	}
	// -------------------------------------------

	Check_First_Boot();

	Debug_Step("Tento di leggere la FRAM (I2C)...");

	Load_Config_From_FRAM();

	Debug_Step("Lettura FRAM completata!");

	// --- INVIO IMMEDIATO POST-FOTA ---
	if (FRAM_Read32(FRAM_FOTA_DONE_ADDR) == FOTA_DONE_MAGIC) {
		FRAM_Write32(FRAM_FOTA_DONE_ADDR, 0);
		richiesta_invio_dati = 1;
		flag_invia_fw_only = 1;
		HAL_UART_Transmit(&huart2, (uint8_t*)"\r\n[FOTA] Riavvio post-aggiornamento rilevato: invio conferma al server!\r\n", 73, 100);
	}
	// ---------------------------------


	// --- DEFIBRILLATORE MODEM ---
		// Se un file .bin errato lo ha spento, lo forziamo a 1 all'avvio!
		sys_cfg.modem_abilitato = 1;
		// ----------------------------

	HAL_UART_DeInit(&huart1);
		huart1.Instance = USART1;
		huart1.Init.BaudRate = (sys_cfg.mb_baudrate > 0) ? sys_cfg.mb_baudrate : 9600;
		huart1.Init.WordLength = UART_WORDLENGTH_8B;
		huart1.Init.StopBits = (sys_cfg.mb_stopbits == 2) ? UART_STOPBITS_2 : UART_STOPBITS_1;
		if (sys_cfg.mb_parity == 1)
			huart1.Init.Parity = UART_PARITY_EVEN;
		else if (sys_cfg.mb_parity == 2)
			huart1.Init.Parity = UART_PARITY_ODD;
		else
			huart1.Init.Parity = UART_PARITY_NONE;
		huart1.Init.Mode = UART_MODE_TX_RX;
		huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
		huart1.Init.OverSampling = UART_OVERSAMPLING_16;
		HAL_UART_Init(&huart1);

		// --- INIZIALIZZAZIONE MODBUS SLAVE (USART6) ---
		    HAL_UART_DeInit(&huart6);
		    huart6.Instance = USART6;
		    huart6.Init.BaudRate = (sys_cfg.mbs_baud > 0) ? sys_cfg.mbs_baud : 9600;
		    huart6.Init.WordLength = (sys_cfg.mbs_par > 0) ? UART_WORDLENGTH_9B : UART_WORDLENGTH_8B;
		    huart6.Init.StopBits = (sys_cfg.mbs_stop == 2) ? UART_STOPBITS_2 : UART_STOPBITS_1;
		    if (sys_cfg.mbs_par == 1)
		        huart6.Init.Parity = UART_PARITY_EVEN;
		    else if (sys_cfg.mbs_par == 2)
		        huart6.Init.Parity = UART_PARITY_ODD;
		    else
		        huart6.Init.Parity = UART_PARITY_NONE;
		    huart6.Init.Mode = UART_MODE_TX_RX;
		    huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
		    huart6.Init.OverSampling = UART_OVERSAMPLING_16;
		    HAL_UART_Init(&huart6);

		    HAL_NVIC_SetPriority(USART6_IRQn, 0, 0);
		    HAL_NVIC_EnableIRQ(USART6_IRQn);
		    // ----------------------------------------------

		// --- 1. ABILITAZIONE INTERRUPT E PULL-UP MODBUS ---
				HAL_NVIC_SetPriority(USART1_IRQn, 0, 0);
				HAL_NVIC_EnableIRQ(USART1_IRQn);


	Applica_Power_Management();
	Test_Memorie();

	timer_spegnimento_esp = HAL_GetTick();

	HAL_NVIC_SetPriority(USART2_IRQn, 0, 0);
	HAL_NVIC_EnableIRQ(USART2_IRQn);

	HAL_UART_Receive_IT(&huart3, (uint8_t*) &rx_byte_esp, 1);
	HAL_UART_Receive_IT(&huart4, (uint8_t*) &rx_byte_modem, 1);
	HAL_UART_Receive_IT(&huart2, (uint8_t*) &rx_byte_debug, 1);
		if (sys_cfg.mbs_en == 1) {
			HAL_UART_Receive_IT(&huart6, (uint8_t*) &rx_byte_mbs, 1); // <--- PORTATA SU USART 6
		}

		HAL_Delay(1500); // Diamo 1,5 second0 all'ESP32 per accendere il server web


	HAL_UART_Transmit(&huart3,
			(uint8_t*) "\r\n========================================\r\n", 44,
			100);
	HAL_UART_Transmit(&huart3,
			(uint8_t*) "[SYS] STM32 AVVIATO. PRONTO ALL'USO!\r\n", 40, 100);
	HAL_UART_Transmit(&huart3,
			(uint8_t*) "========================================\r\n", 44, 100);

	if (esp_abilitato)
		Invia_Sync_a_ESP32();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

	Ripristina_Totalizzatori(); // <-- CARICA I TOTALIZZATORI AL RIAVVIO!

		for (int i = 0; i < 6; i++) {
			vecchi_impulsi_log[i] = current_log.totalizzatore[i];
			vecchi_impulsi_neg_log[i] = current_log.totalizzatore_neg[i];
			ultimi_impulsi_stampati[i] = current_log.totalizzatore[i];
			ultimi_impulsi_neg_stampati[i] = current_log.totalizzatore_neg[i];
		}

		while (1) {
		HAL_IWDG_Refresh(&hiwdg); // <-- KICK THE DOG! (Tutto ok)


		// --- GESTIONE 3 LED DI STATO (PB5, PB6, PB7) ---
		Gestione_LED();
		// -----------------------------------------------


		// --- STAMPA SICURA DEL WAKEUP ---
				if (flag_stampa_wk == 1) {
					flag_stampa_wk = 0;
					HAL_UART_Transmit(&huart2, (uint8_t*)"\r\n[WAKEUP] Impulso Modbus su PD3 (PC817) rilevato!\r\n", 52, 100);
				}
				// --------------------------------

		// --- SPEGNIMENTO USCITE DIGITALI DOPO 50ms ---
		uint32_t current_tick_out = HAL_GetTick();
		for (int o = 0; o < 6; o++) {
			if (out_state[o] == 1 && (current_tick_out - out_timer[o]) >= 50) {
				uint16_t out_pin;
				GPIO_TypeDef *out_port;
				if (o == 0) {
					out_pin = GPIO_PIN_4;
					out_port = GPIOD;
				} else if (o == 1) {
					out_pin = GPIO_PIN_5;
					out_port = GPIOD;
				} else if (o == 2) {
					out_pin = GPIO_PIN_6;
					out_port = GPIOD;
				} else if (o == 3) {
					out_pin = GPIO_PIN_7;
					out_port = GPIOD;
				} else if (o == 4) {
					out_pin = GPIO_PIN_15;
					out_port = GPIOD;
				} else if (o == 5) {
					out_pin = GPIO_PIN_5;
					out_port = GPIOC;
				}

				HAL_GPIO_WritePin(out_port, out_pin, GPIO_PIN_RESET);
				out_state[o] = 0;
			}
		}
		// ----------------------------------------------

		// Riavvio Sicuro Seriali ---
				if (huart2.RxState == HAL_UART_STATE_READY)
					HAL_UART_Receive_IT(&huart2, (uint8_t*) &rx_byte_debug, 1);
				if (huart3.RxState == HAL_UART_STATE_READY)
					HAL_UART_Receive_IT(&huart3, (uint8_t*) &rx_byte_esp, 1);
				if (huart4.RxState == HAL_UART_STATE_READY)
					HAL_UART_Receive_IT(&huart4, (uint8_t*) &rx_byte_modem, 1);
				if (sys_cfg.mbs_en == 1 && huart6.RxState == HAL_UART_STATE_READY)
					HAL_UART_Receive_IT(&huart6, (uint8_t*) &rx_byte_mbs, 1); // <--- SBLOCCA LO SLAVE MUTO!

				// --- CHIUSURA DELLA FINESTRA MODBUS SLAVE DOPO 5 SECONDI ---
						if (timer_scudo_mbs > 0 && (HAL_GetTick() - timer_scudo_mbs) >= 5000) {
							timer_scudo_mbs = 0;
							Applica_Power_Management(); // Spegne la RS485 se il sistema stava dormendo
							HAL_UART_Transmit(&huart2, (uint8_t*)"\r\n[MBS] Finestra temporale chiusa. Modbus Slave bloccato.\r\n", 60, 100);
						}

		// --- SALVATAGGIO LIVE FRAM ---
		if (richiesta_salvataggio_tot == 1) {
			richiesta_salvataggio_tot = 0; // Abbassa la bandierina
			Salva_Tot_Live_FRAM();        // Scrive in memoria in 2 millisecondi
		}
		// -----------------------------

		Gestione_Modem_Task();

		Processa_Modbus_Slave();

		Gestione_Modbus_Master_Task();

		if (richiesta_risveglio == 1) {
			richiesta_risveglio = 0;
			Applica_Power_Management();
		}

		// --- TIMEOUT ESP32: 3 minuti senza comandi/ping (non spegne durante TX modem) ---
				if (esp_abilitato == 1
						&& mdm_task_active == 0
						&& (HAL_GetTick() - timer_spegnimento_esp) > 180000) {



					// ==========================================================
					// 1. SVEGLIA E SPEGNIMENTO MORBIDO ESP32 (Antenna Clean-up)
					// ==========================================================
					HAL_UART_Transmit(&huart2, (uint8_t*)"\r\n[SYS] Spegnimento sicuro WiFi in corso...\r\n", 45, 100);
					HAL_UART_Transmit(&huart3, (uint8_t*)"SYNC:SHUTDOWN\n", 14, 100);

					// Ora l'STM32 aspetta attivamente ed elabora le stringhe dell'ESP32 prima di ucciderlo!
					for (int i = 0; i < 15; i++) {
						if (cmd_ready == 1) {
							static char comando_sicuro[256];
							strncpy(comando_sicuro, (char*) rx_buffer_esp, 255);
							comando_sicuro[255] = '\0';
							rx_idx_esp = 0;
							cmd_ready = 0;
							elabora_comando_esp(comando_sicuro);
						}
						HAL_Delay(100);
						HAL_IWDG_Refresh(&hiwdg);
					}
					// ==========================================================

					esp_abilitato = 0;
					Applica_Power_Management();
					if (fase_warmup == 0 && sys_cfg.modo_lavoro == 0
							&& mdm_task_active == 0 && richiesta_invio_dati == 0
							&& richiesta_invio_sms == 0 && richiesta_csq == 0)
						Entra_In_Letargo();
				}

		// --- GESTIONE SICURA COMANDI ESP32 ---
		if (cmd_ready == 1) {
			static char comando_sicuro[256];
			strncpy(comando_sicuro, (char*) rx_buffer_esp, 255);
			comando_sicuro[255] = '\0';

			rx_idx_esp = 0;
			cmd_ready = 0; // Liberiamo subito la seriale!

			elabora_comando_esp(comando_sicuro);
		}

		// --- GESTIONE SICURA COMANDI DEBUG PC ---
				if (cmd_ready_debug == 1) {
					static char comando_sicuro_dbg[256];
					strncpy(comando_sicuro_dbg, (char*) rx_buffer_debug, 255);
					comando_sicuro_dbg[255] = '\0';

					rx_idx_debug = 0;
					cmd_ready_debug = 0; // Liberiamo subito la seriale!

					elabora_comando_esp(comando_sicuro_dbg);
				}
				Esegui_Core_Tasks();

			} // <--- QUESTA CHIUDE IL WHILE(1)
		    /* USER CODE END WHILE */

		    /* USER CODE BEGIN 3 */

		  /* USER CODE END 3 */
		} // <--- QUESTA CHIUDE IL MAIN()

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_HSE
                              |RCC_OSCILLATORTYPE_LSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV4;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_10;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief IWDG Initialization Function
  * @param None
  * @retval None
  */
static void MX_IWDG_Init(void)
{

  /* USER CODE BEGIN IWDG_Init 0 */

  /* USER CODE END IWDG_Init 0 */

  /* USER CODE BEGIN IWDG_Init 1 */

  /* USER CODE END IWDG_Init 1 */
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_256;
  hiwdg.Init.Reload = 4095;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN IWDG_Init 2 */

  /* USER CODE END IWDG_Init 2 */

}

/**
  * @brief RTC Initialization Function
  * @param None
  * @retval None
  */
static void MX_RTC_Init(void)
{

  /* USER CODE BEGIN RTC_Init 0 */

  /* USER CODE END RTC_Init 0 */

  RTC_TimeTypeDef sTime = {0};
  RTC_DateTypeDef sDate = {0};

  /* USER CODE BEGIN RTC_Init 1 */

  /* USER CODE END RTC_Init 1 */

  /** Initialize RTC Only
  */
  hrtc.Instance = RTC;
  hrtc.Init.HourFormat = RTC_HOURFORMAT_24;
  hrtc.Init.AsynchPrediv = 127;
  hrtc.Init.SynchPrediv = 255;
  hrtc.Init.OutPut = RTC_OUTPUT_DISABLE;
  hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
  hrtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;
  if (HAL_RTC_Init(&hrtc) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE BEGIN Check_RTC_BKUP */
  HAL_PWR_EnableBkUpAccess();
  	if (HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR1) == 0x9999) {
  		// L'orologio sta già andando grazie alla batteria!
  		// Riattiviamo solo l'interrupt del WakeUp per poter fare il Letargo...
  		HAL_RTCEx_SetWakeUpTimer_IT(&hrtc, 0, RTC_WAKEUPCLOCK_RTCCLK_DIV16);

  		// ...e ABORTIAMO la funzione prima che CubeMX resetti la data a zero!
  		return;
  	}
  /* USER CODE END Check_RTC_BKUP */

  /** Initialize RTC and set the Time and Date
  */
  sTime.Hours = 0x0;
  sTime.Minutes = 0x0;
  sTime.Seconds = 0x0;
  sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
  sTime.StoreOperation = RTC_STOREOPERATION_RESET;
  if (HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BCD) != HAL_OK)
  {
    Error_Handler();
  }
  sDate.WeekDay = RTC_WEEKDAY_MONDAY;
  sDate.Month = RTC_MONTH_JANUARY;
  sDate.Date = 0x1;
  sDate.Year = 0x0;

  if (HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BCD) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable the WakeUp
  */
  if (HAL_RTCEx_SetWakeUpTimer_IT(&hrtc, 0, RTC_WAKEUPCLOCK_RTCCLK_DIV16) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN RTC_Init 2 */


		// 1. FORZIAMO l'apertura del lucchetto della memoria (paranoia software)
		HAL_PWR_EnableBkUpAccess();

		// 2. Leggiamo cosa c'è dentro
		uint32_t firma = HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR1);

		// 3. Stampiamo il risultato sulla Seriale PC così lo vediamo con i nostri occhi!
		char msg_dbg[64];
		sprintf(msg_dbg, "\r\n[SYS] TEST BATTERIA. FIRMA TROVATA: 0x%lX\r\n",
				firma);
		HAL_UART_Transmit(&huart2, (uint8_t*) msg_dbg, strlen(msg_dbg), 100);

		// Se la firma NON c'è, significa che la batteria era scollegata
		if (firma != 0x9999) {



		// Ora che ho impostato l'ora, lascio la mia "firma" nel registro!
		// Finché la CR2032 è carica, questa firma non si cancellerà mai più.
		HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR1, 0x9999);

	} // <--- IMPORTANTE: CHIUDO LA PARENTESI DELL' IF !

  /* USER CODE END RTC_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 839;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 420;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief UART4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART4_Init(void)
{

  /* USER CODE BEGIN UART4_Init 0 */

  /* USER CODE END UART4_Init 0 */

  /* USER CODE BEGIN UART4_Init 1 */

  /* USER CODE END UART4_Init 1 */
  huart4.Instance = UART4;
  huart4.Init.BaudRate = 115200;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_NONE;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART4_Init 2 */

  /* USER CODE END UART4_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, PE2_RS485_PWR_Pin|PE3_ESP_PWR_Pin|PE4_AIN1_PWR_Pin|PE5_AIN2_PWR_Pin
                          |PE6_AIN3_PWR_Pin|PE7_AN4_PWR_Pin|CS1_W25Q_Pin|PE9_RS485_DIR_Pin
                          |RS485_DIR_SLAVE_Pin|PE11_SH1_EN_Pin|PE12_SH2_EN_Pin|PE13_SH3_EN_Pin
                          |PE14_SH4_EN_Pin|VBAT_READ_EN_Pin|PE0_TPS_EN_Pin|PE1_MODEM_PWR_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(DO6_GPIO_Port, DO6_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, PB0_VREF_EN_Pin|PB12_MODEM_EN_Pin|GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7, GPIO_PIN_RESET);


  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, DO5_Pin|DO1_Pin|DO2_Pin|DO3_Pin
                          |DO4_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : PE2_RS485_PWR_Pin PE3_ESP_PWR_Pin PE4_AIN1_PWR_Pin PE5_AIN2_PWR_Pin
                           PE6_AIN3_PWR_Pin PE7_AN4_PWR_Pin CS1_W25Q_Pin PE9_RS485_DIR_Pin
                           RS485_DIR_SLAVE_Pin PE11_SH1_EN_Pin PE12_SH2_EN_Pin PE13_SH3_EN_Pin
                           PE14_SH4_EN_Pin VBAT_READ_EN_Pin PE0_TPS_EN_Pin PE1_MODEM_PWR_Pin */
  GPIO_InitStruct.Pin = PE2_RS485_PWR_Pin|PE3_ESP_PWR_Pin|PE4_AIN1_PWR_Pin|PE5_AIN2_PWR_Pin
                          |PE6_AIN3_PWR_Pin|PE7_AN4_PWR_Pin|CS1_W25Q_Pin|PE9_RS485_DIR_Pin
                          |RS485_DIR_SLAVE_Pin|PE11_SH1_EN_Pin|PE12_SH2_EN_Pin|PE13_SH3_EN_Pin
                          |PE14_SH4_EN_Pin|VBAT_READ_EN_Pin|PE0_TPS_EN_Pin|PE1_MODEM_PWR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : PC13 PC9 PC12 */
    GPIO_InitStruct.Pin = GPIO_PIN_13|GPIO_PIN_9|GPIO_PIN_12;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    /*Configure GPIO pin : PC8 (STAT LTC4412 - 0=Ext Bat, 1=Int Bat) */
      GPIO_InitStruct.Pin = GPIO_PIN_8;
      GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
      GPIO_InitStruct.Pull = GPIO_NOPULL;
      HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA0 PA1 PA4 PA8
                           PA11 PA12 PA13 PA14
                           PA15 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_4|GPIO_PIN_8
                          |GPIO_PIN_11|GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14
                          |GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : DO6_Pin */
  GPIO_InitStruct.Pin = DO6_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(DO6_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0_VREF_EN_Pin PB12_MODEM_EN_Pin PB5 PB6 PB7 */
  GPIO_InitStruct.Pin = PB0_VREF_EN_Pin|PB12_MODEM_EN_Pin|GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PB1 PB2 PB13 PB14
                           PB15 PB3 */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_13|GPIO_PIN_14
                          |GPIO_PIN_15|GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : WAKEUP_Pin PD3 */
  GPIO_InitStruct.Pin = WAKEUP_Pin|GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : DI1_Pin DI2_Pin DI3_Pin DI4_Pin
                           DI5_Pin DI6_Pin */
  GPIO_InitStruct.Pin = DI1_Pin|DI2_Pin|DI3_Pin|DI4_Pin
                          |DI5_Pin|DI6_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : DO5_Pin DO1_Pin DO2_Pin DO3_Pin
                           DO4_Pin */
  GPIO_InitStruct.Pin = DO5_Pin|DO1_Pin|DO2_Pin|DO3_Pin
                          |DO4_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : PD0 PD1 PD2 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI3_IRQn);

  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}


/* USER CODE BEGIN 4 */

void Gestione_LED(void) {
	uint32_t tk = HAL_GetTick();
	uint8_t blink_1s = ((tk % 2000) < 1000) ? 1 : 0;   // 1s ON / 1s OFF
	uint8_t blink_100ms = ((tk % 200) < 100) ? 1 : 0;  // 100ms ON / 100ms OFF

	// --- LED1 (PB5): 100ms = Warmup | 1s = Telefono Connesso WiFi | Fisso = Risvegliato ---
	if (fase_warmup == 1) {
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, blink_100ms ? GPIO_PIN_SET : GPIO_PIN_RESET);
	} else if (esp_abilitato == 1 && wifi_client_connesso == 1) {
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, blink_1s ? GPIO_PIN_SET : GPIO_PIN_RESET);
	} else {
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_SET);
	}


	// --- LED2 (PB6): Modem ---
	if (mdm_state == MDM_STATE_POWER_OFF || mdm_state == MDM_STATE_SHUTDOWN) {
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
	} else if (mdm_state == MDM_STATE_POWER_ON || mdm_state == MDM_STATE_INIT) {
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET); // Accensione modem: fisso
	} else if (mdm_state == MDM_STATE_NET_WAIT) {
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, blink_1s ? GPIO_PIN_SET : GPIO_PIN_RESET); // Ricerca rete: 1s
	} else {
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, blink_100ms ? GPIO_PIN_SET : GPIO_PIN_RESET); // Invio dati: 100ms
	}

	// --- LED3 (PB7): 100ms = Anomalia Scheda | 1s = Superamento Soglia ---
	float v_led = Batteria_Esterna_Presente() ? current_log.vbat_main : current_log.vbat_int;
	uint8_t anomalia_scheda = (err_fram || err_spi || (v_led > 1.0f && v_led <= 3.0f) || tentativi_invio_falliti > 0) ? 1 : 0;
	uint8_t allarme_soglia = (allarme_picco_attivo || stato_allarme[0] || stato_allarme[1] || stato_allarme[2]) ? 1 : 0;

	if (anomalia_scheda) {
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, blink_100ms ? GPIO_PIN_SET : GPIO_PIN_RESET);
	} else if (allarme_soglia) {
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, blink_1s ? GPIO_PIN_SET : GPIO_PIN_RESET);
	} else {
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
	}
}

// =========================================================================
// MOTORE GEOMETRICO AREA-VELOCITA' E FANGO
// =========================================================================

float Get_Valore_Sorgente(uint8_t src) {
	if (src >= 1 && src <= 4) return current_log.analogici[src - 1];
	if (src >= 11 && src <= 42) return current_log.modbus[src - 11];
	return 0.0f;
}

float Calcola_Area_Profilo(float livello_da_fondo) {
	if (livello_da_fondo <= 0.0f) return 0.0f;

	// --- SCUDO ANTI-PRESSIONE (TETTO DEL TUBO CHIUSO) ---
	if (sys_cfg.av_dim4 > 0.001f && livello_da_fondo > sys_cfg.av_dim4) {
		livello_da_fondo = sys_cfg.av_dim4; // Blocca il livello al soffitto inserito!
	} else if (sys_cfg.av_profilo == 0 && sys_cfg.av_dim1 > 0.001f && livello_da_fondo > sys_cfg.av_dim1) {
		livello_da_fondo = sys_cfg.av_dim1; // Nel tubo circolare usa il diametro di default
	}
	// ----------------------------------------------------

	float area = 0.0f;

	if (sys_cfg.av_profilo == 0) { // 0 = TUBO CIRCOLARE
		float d = sys_cfg.av_dim1; // Diametro
		if (d > 0.0f) {
			if (livello_da_fondo >= d) {
				float r = d / 2.0f;
				area = 3.14159265f * r * r;
			} else {
				float r = d / 2.0f;
				float cos_theta_mezzi = (r - livello_da_fondo) / r;
				if (cos_theta_mezzi > 1.0f) cos_theta_mezzi = 1.0f;
				if (cos_theta_mezzi < -1.0f) cos_theta_mezzi = -1.0f;
				float theta = 2.0f * acosf(cos_theta_mezzi);
				area = 0.5f * r * r * (theta - sinf(theta));
			}
		}
	} else if (sys_cfg.av_profilo == 1) { // 1 = CANALE RETTANGOLARE
		float b = sys_cfg.av_dim1; // Base
		area = b * livello_da_fondo;
	} else if (sys_cfg.av_profilo == 2) { // 2 = CANALE TRAPEZOIDALE
		float b_min = sys_cfg.av_dim1; // Base sul fondo
		float b_max = sys_cfg.av_dim2; // Base in cima
		float h_max = sys_cfg.av_dim3; // Altezza totale del canale
		if (h_max > 0.0f) {
			float l_effettivo = (livello_da_fondo > h_max) ? h_max : livello_da_fondo;
			float larghezza_pelo_libero = b_min + ((b_max - b_min) * (l_effettivo / h_max));
			area = ((b_min + larghezza_pelo_libero) * l_effettivo) / 2.0f;
		}
	} else if (sys_cfg.av_profilo == 4) { // 4 = PROFILO A U
			float b = sys_cfg.av_dim1; // Larghezza totale
			if (b > 0.0f) {
				float r = b / 2.0f;
				if (livello_da_fondo <= r) {
					float cos_theta_mezzi = (r - livello_da_fondo) / r;
					if (cos_theta_mezzi > 1.0f) cos_theta_mezzi = 1.0f;
					if (cos_theta_mezzi < -1.0f) cos_theta_mezzi = -1.0f;
					float theta = 2.0f * acosf(cos_theta_mezzi);
					area = 0.5f * r * r * (theta - sinf(theta));
				} else {
					float area_semicerchio = 0.5f * 3.14159265f * r * r;
					float altezza_pareti = livello_da_fondo - r;
					float area_rettangolo = b * altezza_pareti;
					area = area_semicerchio + area_rettangolo;
				}
			}

		// ---> INIZIO INNESTO GEOMETRIA LIBERA <---
		} else if (sys_cfg.av_profilo == 5) { // 5 = GEOMETRIA LIBERA (Tabella 10 Punti)
			float area_tot = 0.0f;
			for (int i = 0; i < 9; i++) {
				float h1 = sys_cfg.av_free_h[i];
				float w1 = sys_cfg.av_free_w[i];
				float h2 = sys_cfg.av_free_h[i+1];
				float w2 = sys_cfg.av_free_w[i+1];

				// Se l'altezza non cresce, significa che abbiamo finito i punti validi inseriti dall'utente
				if (h2 <= h1) break;

				if (livello_da_fondo > h1) {
					// Trova quanto è alta questa "fetta" d'acqua
					float h_calcolo = (livello_da_fondo > h2) ? h2 : livello_da_fondo;
					float dh = h_calcolo - h1;

					// Interpolazione lineare per trovare la larghezza esatta a questa altezza
					float w_calcolo = w1 + ((w2 - w1) * (dh / (h2 - h1)));

					// Calcolo area del trapezio per questa fetta e somma all'area totale
					area_tot += ((w1 + w_calcolo) * dh) / 2.0f;
				}
			}
			area = area_tot;
		}
		// ---> FINE INNESTO GEOMETRIA LIBERA <---

		return area;
	}


float Calcola_Area_Velocita(void) {
	if (sys_cfg.av_en == 0) return 0.0f;

	float liv_sensore = Get_Valore_Sorgente(sys_cfg.av_liv_src);
	if (liv_sensore <= -9000.0f) return 0.0f; // Protezione Modbus
	liv_sensore += sys_cfg.av_calib; // <--- APPLICAZIONE CALIBRAZIONE SOFTWARE

	float q_m3_s = 0.0f; // Base fissa in Metri Cubi al Secondo

	// ==========================================
	// MODO 1: AREA X VELOCITÀ (SCARPETTE / DOPPLER)
	// ==========================================
	if (sys_cfg.av_en == 1) {
		float velocita = Get_Valore_Sorgente(sys_cfg.av_vel_src);
		if (velocita <= -9000.0f) return 0.0f;

		float livello_vero_acqua = liv_sensore + sys_cfg.av_sens_off;
		if (livello_vero_acqua <= sys_cfg.av_sludge) return 0.0f;

		float area_totale = Calcola_Area_Profilo(livello_vero_acqua);
		float area_fango = Calcola_Area_Profilo(sys_cfg.av_sludge);
		float area_utile = area_totale - area_fango;

		if (area_utile < 0.0f) area_utile = 0.0f;
		q_m3_s = area_utile * velocita; // m2 * m/s = m3/s
	}
	// ==========================================
	// MODO 2: STRAMAZZI E CURVE CUSTOM
	// ==========================================
	else if (sys_cfg.av_en == 2) {
		float h_battente = liv_sensore - sys_cfg.av_sens_off;
		if (h_battente <= 0.001f) return 0.0f;

		if (sys_cfg.av_profilo == 15) {
					// TABELLA CUSTOM: L'utente ha già inserito i valori nell'unità scelta!
					float q_custom = 0.0f;
					for (int i = 0; i < 9; i++) {
						float h1 = sys_cfg.av_free_h[i];
						float q1 = sys_cfg.av_free_w[i];
						float h2 = sys_cfg.av_free_h[i+1];
						float q2 = sys_cfg.av_free_w[i+1];

						if (h2 <= h1) {
							if (h_battente > h1) q_custom = q1;
							break;
						}
						if (h_battente >= h1 && h_battente <= h2) {
							q_custom = q1 + ((q2 - q1) * ((h_battente - h1) / (h2 - h1)));
							break;
						} else if (h_battente > h2 && i == 8) {
							q_custom = q2;
						}
					}
					return q_custom; // Restituisce direttamente, by-passando la conversione!

		} else if (sys_cfg.av_profilo == 17) {
					// 17. Formula Esponenziale Universale (Parshall / Venturi / Khafagi) -> Q = k * H^n
					q_m3_s = sys_cfg.av_dim1 * powf(h_battente, sys_cfg.av_dim2);
				}

				// STRAMAZZI STANDARD
						if (sys_cfg.av_profilo == 10) {					q_m3_s = 1.838f * sys_cfg.av_dim1 * powf(h_battente, 1.5f);
				} else if (sys_cfg.av_profilo == 16) {
					// 16. Stramazzo Rettangolare Contratto (Formula di Francis Adattiva)
					uint8_t n_contrazioni = 0;
					if (sys_cfg.av_dim2 > 0.001f) n_contrazioni++; // Lato SX staccato dal muro
					if (sys_cfg.av_dim3 > 0.001f) n_contrazioni++; // Lato DX staccato dal muro

					float larghezza_effettiva = sys_cfg.av_dim1 - (0.1f * (float)n_contrazioni * h_battente);
					if (larghezza_effettiva < 0.0f) larghezza_effettiva = 0.0f; // Protezione fisica anti-negativo

					q_m3_s = 1.838f * larghezza_effettiva * powf(h_battente, 1.5f);
				} else if (sys_cfg.av_profilo == 11) {
					q_m3_s = 0.373f * powf(h_battente, 2.5f);
				} else if (sys_cfg.av_profilo == 12) {
					q_m3_s = 0.572f * powf(h_battente, 2.5f);
				} else if (sys_cfg.av_profilo == 13) {
					q_m3_s = 0.796f * powf(h_battente, 2.5f);
				} else if (sys_cfg.av_profilo == 14) {
					q_m3_s = 1.380f * powf(h_battente, 2.5f);
				}
			}
	// ==========================================
	// CONVERSIONE FINALE ALL'UNITÀ SCELTA
	// ==========================================
	if (sys_cfg.av_unit == 1) return q_m3_s;           // m3/s
	if (sys_cfg.av_unit == 2) return q_m3_s * 1000.0f; // l/s
	return q_m3_s * 3600.0f;                           // Default 0: m3/h
}

void Processa_Modbus_Slave(void) {
	// 1. Blocco Webserver: se disabilitato, ignora tutto e svuota il buffer
	if (sys_cfg.mbs_en == 0) {
		mbs_rx_idx = 0;
		return;
	}

	// 2. LA SERRATURA: Risponde SOLO nei 5 secondi successivi al "tocco" su PD3!
	if (timer_scudo_mbs == 0 || (HAL_GetTick() - timer_scudo_mbs) > 5000) {
		mbs_rx_idx = 0; // Scarta in silenzio qualsiasi interrogazione clandestina!
		return;
	}

	if (mbs_rx_idx == 0) return;

	// Modbus tramite PC/USB è lento a sparare i byte. Usiamo 20ms di tolleranza!
	if ((HAL_GetTick() - mbs_last_rx_time) > 20) {

		// --- SPIA DIAGNOSTICA (STAMPA L'INTERO PACCHETTO HEX) ---
		char dbg_mbs[128];
		int pos = sprintf(dbg_mbs, "\r\n[MBS] Ricevuti %d byte: ", mbs_rx_idx);

		for(int k = 0; k < mbs_rx_idx && k < 30; k++) {
			pos += sprintf(dbg_mbs + pos, "%02X ", mbs_rx_buf[k]);
		}
		sprintf(dbg_mbs + pos, "\r\n");
		HAL_UART_Transmit(&huart2, (uint8_t*)dbg_mbs, strlen(dbg_mbs), 100);
		// --------------------------------------------------------

		// --- FILTRO ANTI-SPAZZATURA DA RISVEGLIO ---
		if (mbs_rx_idx < 4) {
			mbs_rx_idx = 0; // Azzera in silenzio il pezzo rotto
			return;
		}

		// 1. Il pacchetto è per noi?
		if (mbs_rx_buf[0] == sys_cfg.mbs_id) {
			uint8_t fc = mbs_rx_buf[1];
			uint8_t len_attesa = 0;

			// La richiesta di lettura (0x03) è SEMPRE lunga 8 byte esatti.
			if (fc == 0x03) len_attesa = 8;

			// 2. Se abbiamo ricevuto ALMENO gli 8 byte necessari...
			if (len_attesa > 0 && mbs_rx_idx >= len_attesa) {

				// 3. Calcoliamo il CRC SOLO sulla lunghezza esatta, ignorando il 9° byte (glitch)!
				uint16_t crc_calc = Calcola_CRC16_Modbus((uint8_t*) mbs_rx_buf, len_attesa - 2);
				uint16_t crc_rx = mbs_rx_buf[len_attesa - 2] | (mbs_rx_buf[len_attesa - 1] << 8);

				if (crc_calc == crc_rx) {

					// 4. Rispondiamo alla richiesta Holding Registers (0x03)
					uint16_t start_reg = (mbs_rx_buf[2] << 8) | mbs_rx_buf[3];
					uint16_t num_regs = (mbs_rx_buf[4] << 8) | mbs_rx_buf[5];

					// Rispondiamo al massimo con 125 registri per volta
					if (num_regs > 0 && num_regs <= 125) {
						uint8_t tx_buf[256];
						tx_buf[0] = sys_cfg.mbs_id;
						tx_buf[1] = 0x03;
						tx_buf[2] = num_regs * 2;
						uint8_t idx = 3;

						for (int r = 0; r < num_regs; r++) {
							uint16_t current_reg = start_reg + r;
							uint16_t val16 = 0;

							// --- LA TUA MAPPATURA INDUSTRIALE IEEE 754 (FLOAT 32) ---
							if (current_reg >= 100 && current_reg <= 107) {
								int ch = (current_reg - 100) / 2;
								float val = current_log.analogici[ch];
								uint32_t *val32 = (uint32_t*) &val;
								if (current_reg % 2 == 0)
									val16 = (*val32 >> 16) & 0xFFFF; // HI
								else
									val16 = *val32 & 0xFFFF; // LO
							} else if (current_reg >= 200
									&& current_reg <= 211) {
								int ch = (current_reg - 200) / 2;
								float val = current_log.portata[ch]
										- current_log.portata_neg[ch];
								uint32_t *val32 = (uint32_t*) &val;
								if (current_reg % 2 == 0)
									val16 = (*val32 >> 16) & 0xFFFF;
								else
									val16 = *val32 & 0xFFFF;
							} else if (current_reg >= 220
									&& current_reg <= 231) {
								int ch = (current_reg - 220) / 2;
								float peso =
										sys_cfg.canali_D[ch].peso_impulso != 0 ?
												sys_cfg.canali_D[ch].peso_impulso :
												1.0f;
								float molt =
										sys_cfg.canali_D[ch].molt_tot != 0 ?
												sys_cfg.canali_D[ch].molt_tot :
												1.0f;
								float val =
										(float) (current_log.totalizzatore[ch]
												- current_log.totalizzatore_neg[ch])
												* peso * molt;
								uint32_t *val32 = (uint32_t*) &val;
								if (current_reg % 2 == 0)
									val16 = (*val32 >> 16) & 0xFFFF;
								else
									val16 = *val32 & 0xFFFF;
							} else if (current_reg == 300
									|| current_reg == 301) {
								float val = current_log.math_portata;
								uint32_t *val32 = (uint32_t*) &val;
								if (current_reg == 300)
									val16 = (*val32 >> 16) & 0xFFFF;
								else
									val16 = *val32 & 0xFFFF;
							} else if (current_reg == 302
									|| current_reg == 303) {
								float val = (float) current_log.math_tot;
								uint32_t *val32 = (uint32_t*) &val;
								if (current_reg == 302)
									val16 = (*val32 >> 16) & 0xFFFF;
								else
									val16 = *val32 & 0xFFFF;


								// --- AGGIUNTA LETTURA MODBUS MASTER (M1 -> M32) ---
																} else if (current_reg >= 400 && current_reg <= 463) {
																int ch = (current_reg - 400) / 2;
																float val = current_log.modbus[ch];
																uint32_t *val32 = (uint32_t*) &val;
																if (current_reg % 2 == 0)
																	val16 = (*val32 >> 16) & 0xFFFF;
																else
																	val16 = *val32 & 0xFFFF;
															// -------------------------------------------------

																} else if (current_reg == 900) {
																								val16 = (uint16_t) (current_log.vbat * 100.0f); // Int16 diretto (CR2032)
																							} else if (current_reg == 901) {
																								val16 = (uint16_t) (current_log.vbat_main * 100.0f); // Int16 diretto (ER34615M)
																							}
							                            // ========================================================
														// NUOVI REGISTRI GEOMETRIA FLOW (500 - 519)
														// ========================================================
														else if (current_reg == 500) {
															val16 = (uint16_t) sys_cfg.av_en; // Int16: 0=Off, 1=Area/Vel, 2=Stramazzo
														} else if (current_reg == 501) {
															val16 = (uint16_t) sys_cfg.av_profilo; // Int16: Tipo Tubo (0=Circolare, 1=Rett...)
														}
															else if (current_reg >= 502 && current_reg <= 519) { // <--- AGGIORNATO A 519
																	// Variabili Float32 (2 Registri ciascuna)
																	float val_f = 0.0f;
																	if (current_reg == 502 || current_reg == 503) val_f = sys_cfg.av_dim1;
																	else if (current_reg == 504 || current_reg == 505) val_f = sys_cfg.av_dim2;
																	else if (current_reg == 506 || current_reg == 507) val_f = sys_cfg.av_dim3;
																	else if (current_reg == 508 || current_reg == 509) val_f = sys_cfg.av_dim4; // <--- NUOVO: ALTEZZA MAX CHIUSURA
																	else if (current_reg == 510 || current_reg == 511) val_f = sys_cfg.av_sens_off;
																	else if (current_reg == 512 || current_reg == 513) val_f = sys_cfg.av_sludge;
																	else if (current_reg == 514 || current_reg == 515) val_f = sys_cfg.av_calib;
																	else if (current_reg == 516 || current_reg == 517) val_f = (float)sys_cfg.av_liv_src;
																	else if (current_reg == 518 || current_reg == 519) val_f = (float)sys_cfg.av_vel_src;

																	uint32_t *val32 = (uint32_t*) &val_f;
																	if (current_reg % 2 == 0) val16 = (*val32 >> 16) & 0xFFFF; // HI
																	else val16 = *val32 & 0xFFFF; // LO
																}

							tx_buf[idx++] = (val16 >> 8) & 0xFF;
							tx_buf[idx++] = val16 & 0xFF;
						}

						// Calcola CRC di risposta
						uint16_t tx_crc = Calcola_CRC16_Modbus(tx_buf, idx);
						tx_buf[idx++] = tx_crc & 0xFF;
						tx_buf[idx++] = (tx_crc >> 8) & 0xFF;

						// --- TRASMISSIONE CHIP RS485 SLAVE (TX) ---
												HAL_GPIO_WritePin(GPIOE, GPIO_PIN_10, GPIO_PIN_SET);
												HAL_UART_Transmit(&huart6, tx_buf, idx, 100); // <--- PORTATA SU USART 6
												// Attesa millimetrica per assicurare la fine dell'invio prima di spegnere
												for (volatile int d = 0; d < 2000; d++) {
												}
												HAL_GPIO_WritePin(GPIOE, GPIO_PIN_10, GPIO_PIN_RESET);


					}
				}
			}
		}
		// Reset buffer per essere pronti al prossimo pacchetto
		mbs_rx_idx = 0;
	}
}

void Check_Capacita_Flash(void) {
	uint8_t tx_data[4] = { 0x9F, 0x00, 0x00, 0x00 };
	uint8_t rx_data[4] = { 0 };

	HAL_GPIO_WritePin(CS1_W25Q_GPIO_Port, CS1_W25Q_Pin, GPIO_PIN_RESET);
	HAL_SPI_TransmitReceive(&hspi1, tx_data, rx_data, 4, 100);
	HAL_GPIO_WritePin(CS1_W25Q_GPIO_Port, CS1_W25Q_Pin, GPIO_PIN_SET);

	char msg[128];
	sprintf(msg, "[SYS] Memoria SPI ID: %02X %02X %02X - ", rx_data[1],
			rx_data[2], rx_data[3]);
	HAL_UART_Transmit(&huart2, (uint8_t*) msg, strlen(msg), 100);

	if (rx_data[1] == 0xEF) {
		err_spi = 0;
		if (rx_data[3] == 0x17) {
			HAL_UART_Transmit(&huart2, (uint8_t*) "W25Q64 (8 MegaByte)\r\n", 21,
					100);
		} else if (rx_data[3] == 0x18) {
			HAL_UART_Transmit(&huart2, (uint8_t*) "W25Q128 (16 MegaByte)\r\n",
					23, 100);
		} else {
			HAL_UART_Transmit(&huart2, (uint8_t*) "Sconosciuta\r\n", 13, 100);
		}
	} else {
		err_spi = 1;
		HAL_UART_Transmit(&huart2, (uint8_t*) "ERRORE SPI!\r\n", 13, 100);
	}

}

void Svuota_Buffer_Modem(void) {
	__disable_irq(); // Blocca temporaneamente l'interrupt seriale
	mdm_rx_idx = 0;
	mdm_rx_buf[0] = '\0';
	__enable_irq();  // Riattiva l'interrupt
}

void Log_To_FRAM(void) {
	uint32_t ptr = FRAM_Read32(0x08);
	if (ptr < LOG_START_ADDR || ptr > 32000)
		ptr = LOG_START_ADDR;

	current_log.timestamp = prossimo_log_epoch;
	current_log.vbat = Leggi_Batteria_RTC();
	current_log.vbat_main = Leggi_Batteria_Principale();
	current_log.vbat_int = Leggi_Batteria_Interna();
	current_log.sent_flag = 0xFF;
	current_log.crc = Calcola_CRC32((uint8_t*) &current_log,
			sizeof(LogRecord) - 4);

	HAL_I2C_Mem_Write(&hi2c1, FRAM_ADDR, ptr, I2C_MEMADD_SIZE_16BIT,
			(uint8_t*) &current_log, sizeof(LogRecord), 500);
	ptr += sizeof(LogRecord);

	if (ptr >= 26000) {
		Scarica_FRAM_Su_Flash();
		ptr = LOG_START_ADDR;
	}
	FRAM_Write32(0x08, ptr);
}

void Invia_Comando_Modem(const char *cmd) {
	HAL_UART_Transmit(&huart4, (uint8_t*) cmd, strlen(cmd), 1000);
	HAL_UART_Transmit(&huart2, (uint8_t*) "[MDM->] ", 8, 100);
	HAL_UART_Transmit(&huart3, (uint8_t*) "[MDM->] ", 8, 100); // <-- Specchio su Web!
	HAL_UART_Transmit(&huart2, (uint8_t*) cmd, strlen(cmd), 100);
	HAL_UART_Transmit(&huart3, (uint8_t*) cmd, strlen(cmd), 100); // <-- Specchio su Web!
	HAL_UART_Transmit(&huart2, (uint8_t*) "\n", 1, 100);
	HAL_UART_Transmit(&huart3, (uint8_t*) "\n", 1, 100); // <-- Specchio su Web!
}

uint8_t Attendi_Risposta_Modem(const char *atteso1, const char *atteso2, uint32_t timeout) {
	uint32_t start = HAL_GetTick();
	uint8_t esito = 0;
	while ((HAL_GetTick() - start) < timeout) {
			HAL_IWDG_Refresh(&hiwdg); // <-- KICK THE DOG ANCHE QUI!

			Gestione_LED();
			Esegui_Core_Tasks(); // <--- LA MAGIA! CAMPIONA MENTRE ASPETTA IL MODEM!
			Gestione_Modbus_Master_Task(); // <--- MANTIENE ATTIVO IL POLLING RS485 ANCHE DURANTE L'INVIO LTE!


			if (atteso1 != NULL && strstr((char*) mdm_rx_buf, atteso1) != NULL) {
			esito = 1;
			break;
		}
		if (atteso2 != NULL && strstr((char*) mdm_rx_buf, atteso2) != NULL) {
			esito = 2;
			break;
		}
		HAL_Delay(10);
	}
	HAL_UART_Transmit(&huart2, (uint8_t*) "[MDM<-] ", 8, 100);
	HAL_UART_Transmit(&huart3, (uint8_t*) "[MDM<-] ", 8, 100); // <-- Specchio su Web!

	if (strlen((char*) mdm_rx_buf) > 0) {
		HAL_UART_Transmit(&huart2, (uint8_t*) mdm_rx_buf,
				strlen((char*) mdm_rx_buf), 500);
		HAL_UART_Transmit(&huart3, (uint8_t*) mdm_rx_buf,
				strlen((char*) mdm_rx_buf), 500); // <-- Specchio su Web!
	} else {
		HAL_UART_Transmit(&huart2, (uint8_t*) "(Silenzio...)\r\n", 15, 100);
		HAL_UART_Transmit(&huart3, (uint8_t*) "(Silenzio...)\r\n", 15, 100); // <-- Specchio su Web!
	}
	return esito;
}

uint8_t Forza_Rete_Veloce_FOTA(void) {
	if (!is_bg95) return 1; // L'EG800 è già 4G/2G veloce

	Svuota_Buffer_Modem();
	Invia_Comando_Modem("AT+QNWINFO\r");
	Attendi_Risposta_Modem("OK", "ERROR", 2000);

	// Se siamo già in LTE-M (eMTC) o 2G (EDGE/GPRS), siamo già veloci
	if (strstr((char*)mdm_rx_buf, "NBIoT") == NULL) {
		HAL_UART_Transmit(&huart2, (uint8_t*)"[FOTA] Rete veloce gia' attiva (LTE-M/2G). Procedo!\r\n", 53, 100);
		return 1;
	}

	HAL_UART_Transmit(&huart2, (uint8_t*)"[FOTA] NB-IoT rilevato! Provo priorita' 2G -> LTE-M (max 60s)...\r\n", 66, 100);
	Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QIDEACT=1\r"); Attendi_Risposta_Modem("OK", "ERROR", 5000);
	Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+CFUN=0\r"); Attendi_Risposta_Modem("OK", "ERROR", 3000);
	Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QCFG=\"nwscanmode\",0,1\r"); Attendi_Risposta_Modem("OK", "ERROR", 1000);
	Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QCFG=\"iotopmode\",0,1\r"); Attendi_Risposta_Modem("OK", "ERROR", 1000); // Solo eMTC
	Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QCFG=\"nwscanseq\",0102,1\r"); Attendi_Risposta_Modem("OK", "ERROR", 1000); // 1° 2G, 2° LTE-M
	Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+CFUN=1\r"); Attendi_Risposta_Modem("OK", "ERROR", 3000);

	uint8_t agganciato = 0;
	uint32_t t0 = HAL_GetTick();
	while ((HAL_GetTick() - t0) < 60000) {
			HAL_IWDG_Refresh(&hiwdg);
			Svuota_Buffer_Modem();
			Invia_Comando_Modem("AT+CGREG?\r"); // 1° 2G GPRS/EDGE dati
			if (Attendi_Risposta_Modem("+CGREG: 0,1", "+CGREG: 0,5", 1000) > 0) { agganciato = 1; break; }
			Svuota_Buffer_Modem();
			Invia_Comando_Modem("AT+CEREG?\r"); // 2° LTE-M dati
			if (Attendi_Risposta_Modem("+CEREG: 0,1", "+CEREG: 0,5", 1000) > 0) { agganciato = 1; break; }
			HAL_Delay(2000);
		}

	if (agganciato) {
		Svuota_Buffer_Modem();
		Invia_Comando_Modem("AT+QIACT=1\r");
		if (Attendi_Risposta_Modem("OK", "ERROR", 60000) == 1) {
			Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QNWINFO\r"); Attendi_Risposta_Modem("OK", "ERROR", 2000);
			return 1;
		}
	}

	// Fallback automatico (riabilita anche NB-IoT ma accetta sia LTE/NB-IoT che 2G dati)
	HAL_UART_Transmit(&huart2, (uint8_t*)"[FOTA] LTE-M/2G non pronti. Ripristino ricerca completa...\r\n", 60, 100);
	Svuota_Buffer_Modem(); Invia_Comando_Modem("ATE0\r"); Attendi_Risposta_Modem("OK", "ERROR", 1000);
	Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+CFUN=0\r"); Attendi_Risposta_Modem("OK", "ERROR", 3000);
	Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QCFG=\"iotopmode\",2,1\r"); Attendi_Risposta_Modem("OK", "ERROR", 1000);
	Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QCFG=\"nwscanseq\",030201,1\r"); Attendi_Risposta_Modem("OK", "ERROR", 1000);
	Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+CFUN=1\r"); Attendi_Risposta_Modem("OK", "ERROR", 3000);

	agganciato = 0;
	t0 = HAL_GetTick();
	while ((HAL_GetTick() - t0) < 90000) {
		HAL_IWDG_Refresh(&hiwdg);
		Svuota_Buffer_Modem();
		Invia_Comando_Modem("AT+CEREG?\r");
		if (Attendi_Risposta_Modem("+CEREG: 0,1", "+CEREG: 0,5", 1000) > 0) { agganciato = 1; break; }
		Svuota_Buffer_Modem();
		Invia_Comando_Modem("AT+CGREG?\r");
		if (Attendi_Risposta_Modem("+CGREG: 0,1", "+CGREG: 0,5", 1000) > 0) { agganciato = 1; break; }
		HAL_Delay(2000);
	}

	if (agganciato) {
		Svuota_Buffer_Modem();
		Invia_Comando_Modem("AT+QIACT=1\r");
		if (Attendi_Risposta_Modem("OK", "ERROR", 60000) == 1) {
			Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QNWINFO\r"); Attendi_Risposta_Modem("OK", "ERROR", 2000);
			return 1;
		}
	}

	HAL_UART_Transmit(&huart2, (uint8_t*)"[FOTA] ERRORE: Impossibile riagganciare la rete dati!\r\n", 55, 100);
	return 0;
}



void Scarica_Nuovo_Firmware_FOTA(uint32_t fw_size) {

	static char cmd[256];
	static char header_req[512];
	static uint8_t buffer_binario[4096];

	// [PUNTO 2] Blocca Esegui_Core_Tasks() (sonde 24V e FRAM) durante tutto il FOTA
	mdm_bloccato_errore_fatale = 1;

	char *url =
			"https://raw.githubusercontent.com/maxtiscali/Datanello-Firmware/main/Datanello_407.bin";
	char *host = "raw.githubusercontent.com";
	char *file_path = "/maxtiscali/Datanello-Firmware/main/Datanello_407.bin";

	HAL_UART_Transmit(&huart2,
			(uint8_t*) "\r\n=================================\r\n", 37, 100);
	HAL_UART_Transmit(&huart2,
			(uint8_t*) "  [FOTA] INIZIO AGGIORNAMENTO GITHUB \r\n", 39, 100);
	HAL_UART_Transmit(&huart2,
			(uint8_t*) "=================================\r\n", 37, 100);

	HAL_UART_Transmit(&huart2,
			(uint8_t*) "[FOTA] 1/4 - Preparazione memoria W25Q...\r\n", 43,
			100);
	W25Q_PrendiBus();
	W25Q_EraseSector(0x000000);

	for (uint32_t addr = 0x001000; addr <= 0x060000; addr += 4096) {
		W25Q_EraseSector(addr);
		HAL_IWDG_Refresh(&hiwdg);
	}

	W25Q_RilasciaBus();
	HAL_UART_Transmit(&huart2, (uint8_t*) "[FOTA] Memoria pulita.\r\n", 24,
			100);

	if (!Forza_Rete_Veloce_FOTA()) {
		HAL_UART_Transmit(&huart2, (uint8_t*)"[FOTA] ANNULLATO per assenza rete.\r\n", 36, 100);
		mdm_bloccato_errore_fatale = 0; // [PUNTO 2] Sblocco uscita 1/4
		return;
	}

	HAL_UART_Transmit(&huart2,
			(uint8_t*) "[FOTA] Configurazione SSL/HTTPS...\r\n", 36, 100);

	Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QHTTPCFG=\"contextid\",1\r"); Attendi_Risposta_Modem("OK", "ERROR", 2000);
	Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QHTTPCFG=\"sslctxid\",1\r"); Attendi_Risposta_Modem("OK", "ERROR", 2000);
	Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QSSLCFG=\"sslversion\",1,4\r"); Attendi_Risposta_Modem("OK", "ERROR", 2000);
	Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QSSLCFG=\"seclevel\",1,0\r"); Attendi_Risposta_Modem("OK", "ERROR", 2000);
	Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QSSLCFG=\"sni\",1,1\r"); Attendi_Risposta_Modem("OK", "ERROR", 2000);
	Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QHTTPCFG=\"requestheader\",1\r"); Attendi_Risposta_Modem("OK", "ERROR", 2000);

	sprintf(cmd, "AT+QHTTPURL=%d,80\r", strlen(url));
	Svuota_Buffer_Modem();
	Invia_Comando_Modem(cmd);

	if (Attendi_Risposta_Modem("CONNECT", "ERROR", 5000) == 1) {
		Svuota_Buffer_Modem();
		HAL_UART_Transmit(&huart4, (uint8_t*) url, strlen(url), 1000);
		if (Attendi_Risposta_Modem("OK", "ERROR", 5000) != 1) {
			HAL_UART_Transmit(&huart2, (uint8_t*)"[FOTA] Errore impostazione URL. Annullo.\r\n", 42, 100);
			mdm_bloccato_errore_fatale = 0; // [PUNTO 2] Sblocco uscita 2/4
			return;
		}
	} else {
		HAL_UART_Transmit(&huart2, (uint8_t*)"[FOTA] Errore QHTTPURL. Annullo.\r\n", 34, 100);
		mdm_bloccato_errore_fatale = 0; // [PUNTO 2] Sblocco uscita 3/4
		return;
	}

	HAL_UART_Transmit(&huart2,
			(uint8_t*) "[FOTA] 2/4 - Download a blocchi (4096 bytes)...\r\n",
			49, 100);

	uint32_t bytes_scaricati = 0;
	uint32_t indirizzo_w25q = 0x001000;
	uint8_t errori_consecutivi = 0;

	while (bytes_scaricati < fw_size) {
		HAL_IWDG_Refresh(&hiwdg);
		uint32_t start_byte = bytes_scaricati;
		uint32_t end_byte = start_byte + 4095;
		if (end_byte >= fw_size)
			end_byte = fw_size - 1;
		uint32_t chunk_len = (end_byte - start_byte) + 1;

		sprintf(header_req,
				"GET %s HTTP/1.1\r\nHost: %s\r\nRange: bytes=%lu-%lu\r\nConnection: close\r\n\r\n",
				file_path, host, start_byte, end_byte);

		Svuota_Buffer_Modem();
		sprintf(cmd, "AT+QHTTPGET=60,%d,20\r", strlen(header_req));
		Invia_Comando_Modem(cmd);

		uint8_t chunk_ok = 0;
		if (Attendi_Risposta_Modem("CONNECT", "ERROR", 65000) == 1) {
			Svuota_Buffer_Modem();
			HAL_UART_Transmit(&huart4, (uint8_t*) header_req,
					strlen(header_req), 1000);

			if (Attendi_Risposta_Modem("+QHTTPGET: 0,206", "ERROR", 65000) == 1) {
				// [PUNTO 3] Finisce di ricevere ",4096\r\n" prima di passare in polling
				HAL_Delay(50);
				HAL_UART_AbortReceive(&huart4);
				__HAL_UART_CLEAR_OREFLAG(&huart4);

				// [PUNTO 3] Timeout modem (18s) < Timeout STM32 (20s)
				HAL_IWDG_Refresh(&hiwdg);
				HAL_UART_Transmit(&huart4, (uint8_t*) "AT+QHTTPREAD=18\r", 16,
						100);

				const char *target = "CONNECT\r\n";
				int tgt_idx = 0;
				uint8_t ready_for_binary = 0;
				uint32_t t_start = HAL_GetTick();

				while ((HAL_GetTick() - t_start) < 10000) {
					HAL_IWDG_Refresh(&hiwdg);
					uint8_t b;
					if (HAL_UART_Receive(&huart4, &b, 1, 10) == HAL_OK) {
						if (b == target[tgt_idx]) {
							tgt_idx++;
							if (tgt_idx == 9) {
								ready_for_binary = 1;
								break;
							}
						} else {
							tgt_idx = 0;
							if (b == target[0])
								tgt_idx = 1;
						}
					}
				}

				if (ready_for_binary) {
					HAL_IWDG_Refresh(&hiwdg);
					if (HAL_UART_Receive(&huart4, buffer_binario, chunk_len, 20000) == HAL_OK) {
						// [PUNTO 3] Svuota tutta la coda "\r\nOK\r\n\r\n+QHTTPREAD: 0\r\n"
						uint32_t t_drain = HAL_GetTick();
						uint8_t dummy_b;
						while ((HAL_GetTick() - t_drain) < 1500) {
							HAL_IWDG_Refresh(&hiwdg);
							if (HAL_UART_Receive(&huart4, &dummy_b, 1, 200) != HAL_OK) break;
						}

						W25Q_PrendiBus();
						for (uint32_t p = 0; p < chunk_len; p += 256) {
							uint32_t write_len = 256;
							if ((chunk_len - p) < 256)
								write_len = (chunk_len - p);
							W25Q_WritePage(indirizzo_w25q + p, &buffer_binario[p],
									write_len);
						}
						W25Q_RilasciaBus();

						indirizzo_w25q += chunk_len;
						bytes_scaricati += chunk_len;
						chunk_ok = 1;
						errori_consecutivi = 0;

						sprintf(cmd, "[FOTA] OK -> Scaricati: %lu / %lu bytes\r\n",
								bytes_scaricati, fw_size);
						HAL_UART_Transmit(&huart2, (uint8_t*) cmd, strlen(cmd),
								100);
					} else {
						// [PUNTO 3] Scarica eventuale coda "+QHTTPREAD: 702" prima del retry
						uint32_t t_drain = HAL_GetTick();
						uint8_t dummy_b;
						while ((HAL_GetTick() - t_drain) < 1000) {
							HAL_IWDG_Refresh(&hiwdg);
							if (HAL_UART_Receive(&huart4, &dummy_b, 1, 200) != HAL_OK) break;
						}
						HAL_UART_Transmit(&huart2,
								(uint8_t*) "[FOTA] Timeout lettura binaria.\r\n", 33, 100);
					}
				} else {
					HAL_UART_Transmit(&huart2,
							(uint8_t*) "[FOTA] Errore Sync CONNECT.\r\n", 29,
							100);
				}
				__HAL_UART_CLEAR_OREFLAG(&huart4);
				Svuota_Buffer_Modem();
				HAL_UART_Receive_IT(&huart4, (uint8_t*) &rx_byte_modem, 1);
			}
		}

		if (!chunk_ok) {
			errori_consecutivi++;
			sprintf(cmd, "[FOTA] Errore blocco (%d/5). Attendo 2s...\r\n", errori_consecutivi);
			HAL_UART_Transmit(&huart2, (uint8_t*) cmd, strlen(cmd), 100);
			for (int w = 0; w < 20; w++) { HAL_Delay(100); HAL_IWDG_Refresh(&hiwdg); }
			if (errori_consecutivi >= 5) {
				HAL_UART_Transmit(&huart2, (uint8_t*)"[FOTA] Troppi errori consecutivi! Annullo FOTA.\r\n", 49, 100);
				mdm_bloccato_errore_fatale = 0; // [PUNTO 2] Sblocco uscita 4/4
				return;
			}
		}
	}

	HAL_UART_Transmit(&huart2,
			(uint8_t*) "[FOTA] 3/4 - Scrittura semafori OTA...\r\n", 40, 100);
	uint8_t header_ota[5];
	header_ota[0] = 0xA5;
	header_ota[1] = (fw_size) & 0xFF;
	header_ota[2] = (fw_size >> 8) & 0xFF;
	header_ota[3] = (fw_size >> 16) & 0xFF;
	header_ota[4] = (fw_size >> 24) & 0xFF;

	W25Q_PrendiBus();
	W25Q_WritePage(0x000000, header_ota, 5);

	// Verifica immediata dei 5 byte scritti e lascia la W25Q SVEGLIA (niente 0xB9!) per il Bootloader
	uint8_t chk_ota[5] = { 0 };
	W25Q_ReadData(0x000000, chk_ota, 5);
	sprintf(cmd, "[FOTA] Verifica W25Q 0x000000: %02X %02X %02X %02X %02X\r\n",
			chk_ota[0], chk_ota[1], chk_ota[2], chk_ota[3], chk_ota[4]);
	HAL_UART_Transmit(&huart2, (uint8_t*) cmd, strlen(cmd), 100);
	HAL_SPI_DeInit(&hspi1);

	FRAM_Write32(FRAM_FOTA_DONE_ADDR, FOTA_DONE_MAGIC);

	HAL_UART_Transmit(&huart2,
			(uint8_t*) "[FOTA] 4/4 - RIAVVIO PER AGGIORNAMENTO (BYE!)...\r\n",
			50, 100);
	HAL_Delay(1000);
	HAL_NVIC_SystemReset();
}


void Scarica_Configurazione_Binaria(uint32_t conf_size) {
    static char cmd[256];
    static char header_req[512];
    static uint8_t buffer_binario[2048]; // <--- CORREZIONE VITALE: Aumentato a 2048 byte!

    char url[256];
        char file_path[128];
        char *host = "raw.githubusercontent.com";

        // Costruiamo il link su misura unendo il percorso base con il seriale della macchina!
        sprintf(url, "https://raw.githubusercontent.com/maxtiscali/Datanello-Firmware/main/Config_Datanello_%s.bin", serial_number);
        sprintf(file_path, "/maxtiscali/Datanello-Firmware/main/Config_Datanello_%s.bin", serial_number);

    HAL_UART_Transmit(&huart2, (uint8_t*)"\r\n=================================\r\n  [FOTA] INIZIO DOWNLOAD CONFIG \r\n=================================\r\n", 94, 100);

    W25Q_PrendiBus();
    W25Q_EraseSector(0x500000);
    W25Q_RilasciaBus();

    Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QHTTPCFG=\"contextid\",1\r"); Attendi_Risposta_Modem("OK", "ERROR", 2000);
    Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QHTTPCFG=\"sslctxid\",1\r"); Attendi_Risposta_Modem("OK", "ERROR", 2000);
    Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QSSLCFG=\"sslversion\",1,4\r"); Attendi_Risposta_Modem("OK", "ERROR", 2000);
    Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QSSLCFG=\"seclevel\",1,0\r"); Attendi_Risposta_Modem("OK", "ERROR", 2000);
    Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QSSLCFG=\"sni\",1,1\r"); Attendi_Risposta_Modem("OK", "ERROR", 2000);
    Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QHTTPCFG=\"requestheader\",1\r"); Attendi_Risposta_Modem("OK", "ERROR", 2000);


    sprintf(cmd, "AT+QHTTPURL=%d,80\r", strlen(url));
    Svuota_Buffer_Modem();
    Invia_Comando_Modem(cmd);

    if (Attendi_Risposta_Modem("CONNECT", "ERROR", 80000)) {
        Svuota_Buffer_Modem();
        HAL_UART_Transmit(&huart4, (uint8_t*) url, strlen(url), 1000);
        Attendi_Risposta_Modem("OK", "ERROR", 10000);
    }

    // --- TRUCCO ANTI-CACHE GITHUB (Inganna i server scaricando sempre il file fresco) ---
    sprintf(header_req, "GET %s?nocache=%lu HTTP/1.1\r\nHost: %s\r\n\r\n", file_path, HAL_GetTick(), host);
    // -----------------------------------------------------------------------------------

    Svuota_Buffer_Modem();
    sprintf(cmd, "AT+QHTTPGET=80,%d\r", strlen(header_req));
    Invia_Comando_Modem(cmd);

    if (Attendi_Risposta_Modem("CONNECT", "ERROR", 80000)) {
        Svuota_Buffer_Modem();
        HAL_UART_Transmit(&huart4, (uint8_t*) header_req, strlen(header_req), 1000);

        if (Attendi_Risposta_Modem("+QHTTPGET: 0,200", "ERROR", 80000)) {
            HAL_UART_AbortReceive(&huart4);
            __HAL_UART_CLEAR_OREFLAG(&huart4);

            HAL_UART_Transmit(&huart4, (uint8_t*) "AT+QHTTPREAD=80\r", 16, 100);

            const char *target = "CONNECT\r\n";
            int tgt_idx = 0;
            uint8_t ready_for_binary = 0;
            uint32_t t_start = HAL_GetTick();

            while ((HAL_GetTick() - t_start) < 5000) {
                uint8_t b;
                if (HAL_UART_Receive(&huart4, &b, 1, 10) == HAL_OK) {
                    if (b == target[tgt_idx]) { tgt_idx++; if (tgt_idx == 9) { ready_for_binary = 1; break; }
                    } else { tgt_idx = (b == target[0]) ? 1 : 0; }
                }
            }

            if (ready_for_binary) {
                // SICUREZZA ASSOLUTA: Previene che array enormi distruggano la memoria RAM
                uint32_t byte_da_ricevere = conf_size;
                if (byte_da_ricevere > 2048) byte_da_ricevere = 2048;

                HAL_UART_Receive(&huart4, buffer_binario, byte_da_ricevere, 5000);


                                // --- SUPER SPIA DOWNLOAD: STAMPA TUTTO IL FILE IN HEX ---
                                char msg_spia[64];
                                sprintf(msg_spia, "\r\n[SPIA] INIZIO DUMP FILE .BIN (%lu byte):\r\n", byte_da_ricevere);
                                HAL_UART_Transmit(&huart2, (uint8_t*)msg_spia, strlen(msg_spia), 100);

                                char hex_buf[10];
                                for (uint32_t k = 0; k < byte_da_ricevere; k++) {
                                    sprintf(hex_buf, "%02X ", buffer_binario[k]);
                                    HAL_UART_Transmit(&huart2, (uint8_t*)hex_buf, strlen(hex_buf), 10);

                                    // Vai a capo ogni 16 byte per renderlo leggibile
                                    if ((k + 1) % 16 == 0) {
                                        HAL_UART_Transmit(&huart2, (uint8_t*)"\r\n", 2, 10);
                                        HAL_IWDG_Refresh(&hiwdg); // Accarezza il cane per non farlo abbaiare
                                    }
                                }
                                HAL_UART_Transmit(&huart2, (uint8_t*)"\r\n[SPIA] FINE DUMP.\r\n", 21, 100);
                                // --------------------------------------------------------

                                W25Q_PrendiBus();
                for (uint32_t p = 0; p < byte_da_ricevere; p += 256) {
                    uint32_t write_len = ((byte_da_ricevere - p) < 256) ? (byte_da_ricevere - p) : 256;
                    W25Q_WritePage(0x500000 + p, &buffer_binario[p], write_len);
                }
                W25Q_RilasciaBus();

                HAL_UART_Transmit(&huart2, (uint8_t*) "[FOTA] Download OK. Trapianto cervello in corso...\r\n", 52, 100);

                // --- PROTEZIONE PARAMETRI CHIAVE ---
                                SystemConfig temp_cfg;
                                W25Q_PrendiBus();
                                W25Q_ReadData(0x500000, (uint8_t*)&temp_cfg, sizeof(SystemConfig));
                                W25Q_RilasciaBus();

                                // Riversiamo le vecchie password e versioni nel nuovo file,
                                // così non cancelliamo il Wi-Fi o le configurazioni hardware vitali!
                                strcpy(temp_cfg.versione_fw, sys_cfg.versione_fw);
                                strcpy(temp_cfg.versione_hw, sys_cfg.versione_hw);
                                strcpy(temp_cfg.nome_dispositivo, sys_cfg.nome_dispositivo);
                                strcpy(temp_cfg.wifi_ssid, sys_cfg.wifi_ssid);
                                strcpy(temp_cfg.wifi_pass, sys_cfg.wifi_pass);
                                temp_cfg.ultimo_cmd_eseguito = sys_cfg.ultimo_cmd_eseguito;

                                                                // =========================================================
                                                                // NUOVO SCUDO: Proteggiamo anche la connessione Ubidots/SIM
                                                                // =========================================================
                                                                strcpy(temp_cfg.apn_modem, sys_cfg.apn_modem);
                                                                strcpy(temp_cfg.ip_server, sys_cfg.ip_server);
                                                                temp_cfg.porta_server = sys_cfg.porta_server;
                                                                strcpy(temp_cfg.api_key, sys_cfg.api_key);

                                                                // Salviamo la vita al Modem e al Modbus Slave!
                                                                temp_cfg.modem_abilitato = sys_cfg.modem_abilitato;
                                                                temp_cfg.mbs_en = sys_cfg.mbs_en;
                                                                // =========================================================

                                // Copia e applicazione definitiva!
                                memcpy(&sys_cfg, &temp_cfg, sizeof(SystemConfig));
                                Save_Config_To_FRAM();

                HAL_UART_Transmit(&huart2, (uint8_t*) "[FOTA] Configurazione Applicata! RIAVVIO...\r\n", 47, 100);
                HAL_Delay(1000);
                HAL_NVIC_SystemReset();

            }
            Svuota_Buffer_Modem();
            HAL_UART_Receive_IT(&huart4, (uint8_t*) &rx_byte_modem, 1);
        }
    }
}
uint8_t Scarica_Firmware_ESP32(uint32_t fw_size) {
	static char cmd[256];
	static char header_req[512];
	static uint8_t buffer_binario[4096];

	char *url =
			"https://raw.githubusercontent.com/maxtiscali/Datanello-Firmware/main/webserver_esp32_c3.ino.bin";
	char *host = "raw.githubusercontent.com";
	char *file_path =
			"/maxtiscali/Datanello-Firmware/main/webserver_esp32_c3.ino.bin";

	HAL_UART_Transmit(&huart2,
			(uint8_t*) "\r\n=================================\r\n", 37, 100);
	HAL_UART_Transmit(&huart2, (uint8_t*) "  [FOTA] INIZIO DOWNLOAD ESP32 \r\n",
			33, 100);
	HAL_UART_Transmit(&huart2,
			(uint8_t*) "=================================\r\n", 37, 100);

	HAL_UART_Transmit(&huart2,
			(uint8_t*) "[FOTA] 1/4 - Preparazione memoria W25Q...\r\n", 43,
			100);
	W25Q_PrendiBus();

	// Area sicura 2 MB: da 0x600000 a 0x7FF000
	for (uint32_t addr = 0x600000; addr <= 0x7FF000; addr += 4096) {
		W25Q_EraseSector(addr);
		HAL_IWDG_Refresh(&hiwdg);
	}

	W25Q_RilasciaBus();
	HAL_UART_Transmit(&huart2, (uint8_t*) "[FOTA] Area ESP32 pulita.\r\n", 27,
			100);

	if (!Forza_Rete_Veloce_FOTA()) {
		HAL_UART_Transmit(&huart2, (uint8_t*)"[FOTA] ESP32 ANNULLATO per assenza rete.\r\n", 42, 100);
		return 0;
	}

	HAL_UART_Transmit(&huart2,
			(uint8_t*) "[FOTA] Configurazione SSL/HTTPS...\r\n", 36, 100);

	Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QHTTPCFG=\"contextid\",1\r"); Attendi_Risposta_Modem("OK", "ERROR", 2000);
	Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QHTTPCFG=\"sslctxid\",1\r"); Attendi_Risposta_Modem("OK", "ERROR", 2000);
	Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QSSLCFG=\"sslversion\",1,4\r"); Attendi_Risposta_Modem("OK", "ERROR", 2000);
	Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QSSLCFG=\"seclevel\",1,0\r"); Attendi_Risposta_Modem("OK", "ERROR", 2000);
	Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QSSLCFG=\"sni\",1,1\r"); Attendi_Risposta_Modem("OK", "ERROR", 2000);
	Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+QHTTPCFG=\"requestheader\",1\r"); Attendi_Risposta_Modem("OK", "ERROR", 2000);

	sprintf(cmd, "AT+QHTTPURL=%d,80\r", strlen(url));
	Svuota_Buffer_Modem();
	Invia_Comando_Modem(cmd);

	if (Attendi_Risposta_Modem("CONNECT", "ERROR", 5000) == 1) {
		Svuota_Buffer_Modem();
		HAL_UART_Transmit(&huart4, (uint8_t*) url, strlen(url), 1000);
		if (Attendi_Risposta_Modem("OK", "ERROR", 5000) != 1) {
			HAL_UART_Transmit(&huart2, (uint8_t*)"[FOTA] Errore impostazione URL ESP32. Annullo.\r\n", 48, 100);
			return 0;
		}
	} else {
		HAL_UART_Transmit(&huart2, (uint8_t*)"[FOTA] Errore QHTTPURL ESP32. Annullo.\r\n", 40, 100);
		return 0;
	}

	HAL_UART_Transmit(&huart2,
			(uint8_t*) "[FOTA] 2/4 - Download ESP32 a blocchi (4096 bytes)...\r\n",
			55, 100);

	uint32_t bytes_scaricati = 0;
	uint32_t indirizzo_w25q = 0x600000;
	uint8_t errori_consecutivi = 0;

	while (bytes_scaricati < fw_size) {
		HAL_IWDG_Refresh(&hiwdg);
		uint32_t start_byte = bytes_scaricati;
		uint32_t end_byte = start_byte + 4095;
		if (end_byte >= fw_size)
			end_byte = fw_size - 1;
		uint32_t chunk_len = (end_byte - start_byte) + 1;

		sprintf(header_req,
				"GET %s HTTP/1.1\r\nHost: %s\r\nRange: bytes=%lu-%lu\r\nConnection: close\r\n\r\n",
				file_path, host, start_byte, end_byte);

		Svuota_Buffer_Modem();
		sprintf(cmd, "AT+QHTTPGET=60,%d,20\r", strlen(header_req));
		Invia_Comando_Modem(cmd);

		uint8_t chunk_ok = 0;
		if (Attendi_Risposta_Modem("CONNECT", "ERROR", 65000) == 1) {
			Svuota_Buffer_Modem();
			HAL_UART_Transmit(&huart4, (uint8_t*) header_req,
					strlen(header_req), 1000);

			if (Attendi_Risposta_Modem("+QHTTPGET: 0,206", "ERROR", 65000) == 1) {
				HAL_UART_AbortReceive(&huart4);
				__HAL_UART_CLEAR_OREFLAG(&huart4);

				HAL_UART_Transmit(&huart4, (uint8_t*) "AT+QHTTPREAD=80\r", 16,
						100);

				const char *target = "CONNECT\r\n";
				int tgt_idx = 0;
				uint8_t ready_for_binary = 0;
				uint32_t t_start = HAL_GetTick();

				while ((HAL_GetTick() - t_start) < 10000) {
					uint8_t b;
					if (HAL_UART_Receive(&huart4, &b, 1, 10) == HAL_OK) {
						if (b == target[tgt_idx]) {
							tgt_idx++;
							if (tgt_idx == 9) {
								ready_for_binary = 1;
								break;
							}
						} else {
							tgt_idx = 0;
							if (b == target[0])
								tgt_idx = 1;
						}
					}
				}

				if (ready_for_binary) {
					if (HAL_UART_Receive(&huart4, buffer_binario, chunk_len, 15000) == HAL_OK) {
						uint32_t t_drain = HAL_GetTick();
						uint8_t dummy_b;
						while ((HAL_GetTick() - t_drain) < 400) {
							if (HAL_UART_Receive(&huart4, &dummy_b, 1, 40) != HAL_OK) break;
						}

						W25Q_PrendiBus();
						for (uint32_t p = 0; p < chunk_len; p += 256) {
							uint32_t write_len = 256;
							if ((chunk_len - p) < 256)
								write_len = (chunk_len - p);
							W25Q_WritePage(indirizzo_w25q + p, &buffer_binario[p],
									write_len);
						}
						W25Q_RilasciaBus();

						indirizzo_w25q += chunk_len;
						bytes_scaricati += chunk_len;
						chunk_ok = 1;
						errori_consecutivi = 0;

						sprintf(cmd, "[FOTA] OK -> Scaricati: %lu / %lu bytes\r\n",
								bytes_scaricati, fw_size);
						HAL_UART_Transmit(&huart2, (uint8_t*) cmd, strlen(cmd),
								100);
					} else {
						HAL_UART_Transmit(&huart2,
								(uint8_t*) "[FOTA] Timeout lettura binaria ESP32.\r\n", 39, 100);
					}
				} else {
					HAL_UART_Transmit(&huart2,
							(uint8_t*) "[FOTA] Errore Sync CONNECT.\r\n", 29,
							100);
				}
				__HAL_UART_CLEAR_OREFLAG(&huart4);
				Svuota_Buffer_Modem();
				HAL_UART_Receive_IT(&huart4, (uint8_t*) &rx_byte_modem, 1);
			}
		}

		if (!chunk_ok) {
			errori_consecutivi++;
			sprintf(cmd, "[FOTA] Errore blocco ESP32 (%d/5). Attendo 2s...\r\n", errori_consecutivi);
			HAL_UART_Transmit(&huart2, (uint8_t*) cmd, strlen(cmd), 100);
			for (int w = 0; w < 20; w++) { HAL_Delay(100); HAL_IWDG_Refresh(&hiwdg); }
			if (errori_consecutivi >= 5) {
				HAL_UART_Transmit(&huart2, (uint8_t*)"[FOTA] Troppi errori consecutivi! Annullo FOTA ESP32.\r\n", 55, 100);
				return 0;
			}
		}
	}

	// 4. LA STAFFETTA: Se l'ESP32 era spento (Letargo), lo accendiamo ora
	if (HAL_GPIO_ReadPin(GPIOE, PE3_ESP_PWR_Pin) == GPIO_PIN_RESET || huart3.Instance == NULL) {
		HAL_UART_Transmit(&huart2, (uint8_t*) "[FOTA] Accensione ESP32 per travaso firmware...\r\n", 49, 100);
		HAL_GPIO_WritePin(GPIOE, PE3_ESP_PWR_Pin, GPIO_PIN_SET);
		if (huart3.Instance == NULL) {
			MX_USART3_UART_Init();
			HAL_UART_Receive_IT(&huart3, (uint8_t*) &rx_byte_esp, 1);
		}
		for (int w = 0; w < 30; w++) {
			HAL_Delay(100);
			HAL_IWDG_Refresh(&hiwdg);
		}
	}

	HAL_UART_Transmit(&huart2,
			(uint8_t*) "[FOTA] 3/4 - Trasferimento comando a ESP32...\r\n", 47,
			100);

	char cmd_esp[64];
	sprintf(cmd_esp, "SYNC:ESP_FOTA,%lu\n", fw_size);
	HAL_UART_Transmit(&huart3, (uint8_t*) cmd_esp, strlen(cmd_esp), 1000);

	// Mantiene alimentato l'ESP32 per 45s e gira i suoi messaggi [DEBUG] su USART2
	HAL_UART_Transmit(&huart2,
			(uint8_t*) "[FOTA] 4/4 - Attesa completamento flash ESP32 (45s)...\r\n",
			56, 100);
	for (int w = 0; w < 450; w++) {
		if (cmd_ready == 1) {
			static char dbg_esp[256];
			strncpy(dbg_esp, (char*) rx_buffer_esp, 255);
			dbg_esp[255] = '\0';
			rx_idx_esp = 0;
			cmd_ready = 0;
			if (strncmp(dbg_esp, "[DEBUG]", 7) == 0) {
				HAL_UART_Transmit(&huart2, (uint8_t*) dbg_esp, strlen(dbg_esp), 100);
				HAL_UART_Transmit(&huart2, (uint8_t*) "\r\n", 2, 100);
			}
		}
		if (huart3.RxState == HAL_UART_STATE_READY) {
			HAL_UART_Receive_IT(&huart3, (uint8_t*) &rx_byte_esp, 1);
		}
		HAL_Delay(100);
		HAL_IWDG_Refresh(&hiwdg);
	}
	return 1;
}



void Gestione_Modem_Task(void) {
	uint32_t adesso = HAL_GetTick();
	static char cmd_buf[256];

#define LOG_MDM(msg) do { \
		HAL_UART_Transmit(&huart2, (uint8_t*)(msg), strlen((char*)(msg)), 100); \
		HAL_UART_Transmit(&huart3, (uint8_t*)(msg), strlen((char*)(msg)), 100); \
	} while(0)

	if (richiesta_abort == 1) {
		richiesta_abort = 0;
		LOG_MDM(
				"\r\n[SYS] !!! INTERRUZIONE FORZATA DA WEB !!! Spegnimento hardware immediato...\r\n");
		HAL_GPIO_WritePin(GPIOE, GPIO_PIN_1, GPIO_PIN_RESET);
		richiesta_invio_dati = 0;
		richiesta_csq = 0;
		mdm_task_active = 0;
		mdm_state = MDM_STATE_SHUTDOWN;
	}

	static uint32_t pending_records_addr[60];
	static int pending_records_count = 0;
	static int max_records_per_payload = 10; // Cambia dinamicamente in base alla rete
	static uint32_t current_scan_addr __attribute__((unused)) = 0;
	static int mqtt_pub_idx = 0;
	static uint8_t ntp_sync_needed = 1;
	static uint8_t last_sync_day = 99;
	static uint8_t attesa_multi_comando = 0;
	//static uint8_t tentativi_invio_falliti = 0;
	static uint8_t target_server = 1;
	static uint8_t s2_invia_report = 0; // Report FW/batterie in coda per Server 2

	RTC_DateTypeDef sD = {0};
		RTC_TimeTypeDef sT = {0};
	HAL_RTC_GetTime(&hrtc, &sT, RTC_FORMAT_BIN);
	HAL_RTC_GetDate(&hrtc, &sD, RTC_FORMAT_BIN);
	if (sD.Date != last_sync_day) {
		ntp_sync_needed = 1;
	}

	switch (mdm_state) {
	case MDM_STATE_POWER_OFF: {
		if (richiesta_invio_dati == 1 || richiesta_csq == 1
				|| richiesta_invio_sms == 1) {
			if (richiesta_invio_dati == 1)
				richiesta_invio_dati = 0;
			mdm_task_active = 1;
			mdm_net_retries = 0;
			target_server = 1; // <--- AGGIUNGI QUESTA RIGA PER RIPARTIRE SEMPRE DAL PRIMO!
			s2_invia_report = 0; // <--- QUI (azzeramento a inizio ciclo)
			if (FRAM_Read32(0x00) == 0)
				current_scan_addr = 0;
			mdm_state = MDM_STATE_POWER_ON;
			if (richiesta_csq == 1)
				LOG_MDM("\r\n[MDM] *** AVVIO SEQUENZA TEST SEGNALE ***\r\n");
			else if (richiesta_invio_sms == 1)
				LOG_MDM("\r\n[MDM] *** AVVIO SEQUENZA EMERGENZA SMS ***\r\n");
			else
				LOG_MDM("\r\n[MDM] *** AVVIO SEQUENZA LTE ***\r\n");
		}
	}
		break;

	case MDM_STATE_POWER_ON:
			LOG_MDM("[MDM] Ciclo scarica profonda...\r\n");
			// Spegniamo per scaricare bene i condensatori
			HAL_GPIO_WritePin(GPIOE, PE1_MODEM_PWR_Pin, GPIO_PIN_RESET);
			for(int i=0; i<15; i++) { HAL_Delay(100); HAL_IWDG_Refresh(&hiwdg); }

			// ACCENDIAMO IL MODEM
			HAL_GPIO_WritePin(GPIOE, PE1_MODEM_PWR_Pin, GPIO_PIN_SET);

			// SILENZIO STAMPA! Lasciamo stabilizzare la tensione per 1 secondo
			// per evitare che l'assorbimento mostruoso corrompa la seriale dell'STM32.
			for(int i=0; i<10; i++) { HAL_Delay(100); HAL_IWDG_Refresh(&hiwdg); }

			LOG_MDM("[MDM] Tensione stabilizzata. Attendo boot del modulo...\r\n");
			Svuota_Buffer_Modem();

			// Torniamo all'attesa semplice V9 (nessuno spam di AT, fa tutto da solo)
			if (Attendi_Risposta_Modem("APP RDY", "RDY", 15000) > 0) {
				LOG_MDM("[MDM] Modem avviato e pronto a ricevere comandi!\r\n");
			} else {
				LOG_MDM("[MDM] Timeout boot. Procedo comunque con i comandi...\r\n");
			}

			Svuota_Buffer_Modem();
			mdm_timer = HAL_GetTick();
			mdm_state = MDM_STATE_INIT;
			break;

		case MDM_STATE_INIT:
			LOG_MDM("[MDM] Tentativo sincronizzazione AT...\r\n");

			// Raffica veloce per allineare al 100% il Baud Rate nel caso si fosse appena svegliato
			Invia_Comando_Modem("AT\r"); HAL_Delay(100);
			Invia_Comando_Modem("AT\r"); HAL_Delay(100);
			Svuota_Buffer_Modem();
			Invia_Comando_Modem("AT\r");

			if (Attendi_Risposta_Modem("OK", "ERROR", 2000) == 1) {
				LOG_MDM("[MDM] Modem RISPONDE! Configuro la radio a freddo...\r\n");

				Svuota_Buffer_Modem();
				Invia_Comando_Modem("ATE0\r");
				Attendi_Risposta_Modem("OK", "ERROR", 1000);

			// 1. SPENGO LA RADIO PER IMPOSTARE LE REGOLE IOT IN SICUREZZA
			Svuota_Buffer_Modem();
			Invia_Comando_Modem("AT+CFUN=0\r");
			Attendi_Risposta_Modem("OK", "ERROR", 2000);

			Svuota_Buffer_Modem();
			Invia_Comando_Modem("AT+CGMM\r");
			Attendi_Risposta_Modem("OK", "ERROR", 2000);

			if (strstr((char*) mdm_rx_buf, "BG95")) {
				is_bg95 = 1;
				LOG_MDM(
						"[MDM] Rilevato BG95. Imposto Fallback (NB-IoT -> LTE-M -> 2G)...\r\n");
				Svuota_Buffer_Modem();
				Invia_Comando_Modem("AT+QCFG=\"nwscanmode\",0,1\r");
				Attendi_Risposta_Modem("OK", "ERROR", 1000);
				Svuota_Buffer_Modem();
				Invia_Comando_Modem("AT+QCFG=\"iotopmode\",2,1\r");
				Attendi_Risposta_Modem("OK", "ERROR", 1000);
				Svuota_Buffer_Modem();
				Invia_Comando_Modem("AT+QCFG=\"nwscanseq\",030201,1\r"); // 1° NB-IoT -> 2° LTE-M -> 3° 2G
				Attendi_Risposta_Modem("OK", "ERROR", 1000);




			} else {
				is_bg95 = 0;
				LOG_MDM("[MDM] Rilevato EG800.\r\n");
			}

			// 2. IMPOSTO APN A RADIO SPENTA (Obbligatorio per reti TIM/Voda IoT)
			Svuota_Buffer_Modem();
			sprintf(cmd_buf, "AT+CGDCONT=1,\"IP\",\"%.31s\"\r",
					sys_cfg.apn_modem);
			Invia_Comando_Modem(cmd_buf);
			Attendi_Risposta_Modem("OK", NULL, 1000);

			// 3. ACCENDO LA RADIO (Applicherà regole e APN simultaneamente e in modo pulito)
			LOG_MDM("[MDM] Regole applicate. Accendo la radio...\r\n");
			Svuota_Buffer_Modem();
			Invia_Comando_Modem("AT+CFUN=1\r");
			Attendi_Risposta_Modem("OK", "ERROR", 3000);

			// AGGIUNTA FONDAMENTALE: Attende 2 secondi fisici per permettere al chip SIM di avviarsi
			HAL_Delay(2000);

			Svuota_Buffer_Modem();
			Invia_Comando_Modem("AT+CPIN?\r");
			Attendi_Risposta_Modem("READY", "ERROR", 2000);
			//Svuota_Buffer_Modem(); Invia_Comando_Modem("AT+COPS=0\r"); Attendi_Risposta_Modem("OK", NULL, 2000);


			            // ==========================================================
						// INIZIO MODIFICA TEMPORANEA: SCANSIONE RETI (AT+COPS=?)
						// ==========================================================
						//LOG_MDM("\r\n[MDM] ATTENZIONE: AVVIO RADAR RETI. PUO' RICHIEDERE FINO A 3 MINUTI...\r\n");
						//Svuota_Buffer_Modem();
						//Invia_Comando_Modem("AT+COPS=?\r");
						// Timeout mostruoso di 180.000 ms (3 minuti).
						// Aspettiamo l' "OK" finale per essere sicuri che ci abbia stampato tutta la lista.
						//Attendi_Risposta_Modem("OK", "ERROR", 180000);
						//LOG_MDM("\r\n[MDM] RADAR COMPLETATO. Riprendo il normale avvio...\r\n");
						// ==========================================================
						// FINE MODIFICA TEMPORANEA
						// ==========================================================


			mdm_timer = HAL_GetTick(); // Azzera il timer dei 5 minuti
			mdm_state = MDM_STATE_NET_WAIT;
		} else {
			LOG_MDM("[MDM] Nessuna risposta. Spegnimento e riprova...\r\n");
			HAL_GPIO_WritePin(GPIOE, PE1_MODEM_PWR_Pin, GPIO_PIN_RESET);
			HAL_Delay(3000); // Scarica i condensatori
			tentativi_invio_falliti++;
			if (tentativi_invio_falliti < 3)
				richiesta_invio_dati = 1;
			mdm_state = MDM_STATE_SHUTDOWN;
		}
		break;

	case MDM_STATE_NET_WAIT: {
		static uint32_t last_poll_time = 0;
		uint32_t tempo_attuale = HAL_GetTick(); // Usa il timer aggiornato in tempo reale

		// Interroghiamo il modem ogni 2 secondi per aggancio rapido
		if (tempo_attuale - last_poll_time > 2000) {

			last_poll_time = tempo_attuale;

			Svuota_Buffer_Modem();
						Invia_Comando_Modem("AT+CEREG?\r");
						if (Attendi_Risposta_Modem("+CEREG: 0,1", "+CEREG: 0,5", 800) > 0) {
							LOG_MDM("[MDM] Rete dati agganciata. Verifico tecnologia...\r\n");

							Svuota_Buffer_Modem();
							Invia_Comando_Modem("AT+QNWINFO\r");
							if (Attendi_Risposta_Modem("OK", NULL, 1000)) {
								// --- LETTURA REALE E ADATTAMENTO PAYLOAD ---
								if (strstr((char*)mdm_rx_buf, "\"eMTC\"") != NULL) {
									LOG_MDM("[MDM] ---> RETE REALE IN USO: 4G (LTE-M)\r\n");
									max_records_per_payload = 20; // Veloce: Pacchetti da ~8 KB
								} else if (strstr((char*)mdm_rx_buf, "\"NBIoT\"") != NULL) {
									LOG_MDM("[MDM] ---> RETE REALE IN USO: NB-IoT\r\n");
									max_records_per_payload = 5;  // Lenta: Pacchetti da ~1 KB
								} else {
									LOG_MDM("[MDM] ---> RETE REALE IN USO: Sconosciuta/Altra\r\n");
									max_records_per_payload = 10;
								}
							}

							// --- MODIFICA TEST CSQ ---
							if (richiesta_csq == 1) {
					Svuota_Buffer_Modem();
					Invia_Comando_Modem("AT+CSQ\r");
					Attendi_Risposta_Modem("OK", "ERROR", 2000);
					LOG_MDM(
							"[MDM] Test Segnale Concluso. Spengo la radio...\r\n");
					mdm_state = MDM_STATE_SHUTDOWN; // Termina e spegne
				} else {
					mdm_state = MDM_STATE_HTTP_CONFIG; // Continua normalmente
				}
				// -------------------------

						} else {
							Svuota_Buffer_Modem();
											Invia_Comando_Modem("AT+CGREG?\r");
											if (Attendi_Risposta_Modem("+CGREG: 0,1", "+CGREG: 0,5", 800) > 0) {


												Svuota_Buffer_Modem();
												Invia_Comando_Modem("AT+QNWINFO\r");
												if (Attendi_Risposta_Modem("OK", NULL, 1000)) {
													if (strstr((char*)mdm_rx_buf, "\"EDGE\"") != NULL || strstr((char*)mdm_rx_buf, "\"GPRS\"") != NULL) {
														LOG_MDM("[MDM] ---> RETE REALE IN USO: 2G (GSM)\r\n");
														max_records_per_payload = 15; // Media: Pacchetti da ~4 KB
													}
												}

					// --- MODIFICA TEST CSQ ---
					if (richiesta_csq == 1) {
						Svuota_Buffer_Modem();
						Invia_Comando_Modem("AT+CSQ\r");
						Attendi_Risposta_Modem("OK", "ERROR", 2000);
						LOG_MDM(
								"[MDM] Test Segnale Concluso. Spengo la radio...\r\n");
						mdm_state = MDM_STATE_SHUTDOWN; // Termina e spegne
					} else {
						mdm_state = MDM_STATE_HTTP_CONFIG; // Continua normalmente
					}
					// -------------------------

				} else {
					LOG_MDM(
							"[MDM] In attesa di rete... (Ricerca in corso)\r\n");
				}
			}
		}

		// Timeout robusto a 5 MINUTI (300.000 ms)
		if (tempo_attuale - mdm_timer > 300000) {
			LOG_MDM("[MDM] Timeout Rete. Spegnimento e Riprova...\r\n");
			HAL_GPIO_WritePin(GPIOE, PE1_MODEM_PWR_Pin, GPIO_PIN_RESET);
			HAL_Delay(3000);
			tentativi_invio_falliti++;
			if (tentativi_invio_falliti < 3) {
				richiesta_invio_dati = 1; // Forza la riaccensione
			} else {
				LOG_MDM(
						"[MDM] FALLITO 3 VOLTE. Rinuncio fino al prossimo giro.\r\n");
				tentativi_invio_falliti = 0;
			}
			mdm_state = MDM_STATE_SHUTDOWN;
		}
	}
		break;

	case MDM_STATE_SMS_SETUP: {
		if (sms_phone_idx == 0 && strlen(sys_cfg.telefono_1) < 5)
			sms_phone_idx++;
		if (sms_phone_idx == 1 && strlen(sys_cfg.telefono_2) < 5)
			sms_phone_idx++;
		if (sms_phone_idx == 2 && strlen(sys_cfg.telefono_3) < 5)
			sms_phone_idx++;

		if (sms_phone_idx > 2) {
			LOG_MDM("\r\n[MDM] Ciclo SMS completato per tutti i numeri.\r\n");
			richiesta_invio_sms = 0;
			sms_phone_idx = 0;
			if (richiesta_invio_dati == 1)
				mdm_state = MDM_STATE_HTTP_CONFIG;
			else
				mdm_state = MDM_STATE_SHUTDOWN;
			break;
		}

		char *num_to_use =
				(sms_phone_idx == 0) ? sys_cfg.telefono_1 :
				(sms_phone_idx == 1) ? sys_cfg.telefono_2 : sys_cfg.telefono_3;

		Svuota_Buffer_Modem();
		Invia_Comando_Modem("AT+CMGF=1\r");
		if (Attendi_Risposta_Modem("OK", "ERROR", 2000)) {
			Svuota_Buffer_Modem();
			Invia_Comando_Modem("AT+CSCS=\"GSM\"\r");
			Attendi_Risposta_Modem("OK", "ERROR", 2000);

			char cmd_sms[64];
			sprintf(cmd_sms, "AT+CMGS=\"%s\"\r", num_to_use);
			Svuota_Buffer_Modem();
			Invia_Comando_Modem(cmd_sms);
			mdm_timer = HAL_GetTick();
			mdm_state = MDM_STATE_SMS_TEXT;
		} else {
			LOG_MDM("[MDM] Errore configurazione modem per SMS.\r\n");
			mdm_state = MDM_STATE_SHUTDOWN;
		}
	}
		break;

	case MDM_STATE_SMS_TEXT:
	    if (strstr((char*) mdm_rx_buf, ">") != NULL) {
	        HAL_Delay(200);

	        char sms_body[160];
	        if (indice_allarme_scattato >= 10) {
	            // SMS DI RIENTRO
	            uint8_t vero_idx = indice_allarme_scattato - 10;
	            sprintf(sms_body, "DATANELLO: RIENTRO ALLARME\nLa Regola %d e' tornata stabile!\nValore attuale: %.2f\nSoglia Impostata: %.2f\x1A",
	                    vero_idx + 1, valore_allarme_scattato, sys_cfg.al_valore[vero_idx]);
	        } else {
	            // SMS DI ATTIVAZIONE
	            sprintf(sms_body, "ALLARME DATANELLO\nRegola %d superata!\nValore: %.2f\nSoglia: %.2f\nMsg: %s\x1A",
	                    indice_allarme_scattato + 1, valore_allarme_scattato,
	                    sys_cfg.al_valore[indice_allarme_scattato],
	                    sys_cfg.al_testo[indice_allarme_scattato]);
	        }

	        Svuota_Buffer_Modem();
	        HAL_UART_Transmit(&huart4, (uint8_t*) sms_body, strlen(sms_body), 2000);
	        LOG_MDM("[MDM] Testo SMS iniettato, in attesa della rete...\r\n");

			mdm_timer = HAL_GetTick();
			mdm_state = MDM_STATE_SMS_WAIT;
		}
		// Se passano 5 secondi e il ">" non arriva, abortiamo questo numero
		else if (HAL_GetTick() - mdm_timer > 5000) {
			LOG_MDM(
					"[MDM] Timeout attesa prompt '>'. Il modem non e' pronto.\r\n");
			HAL_UART_Transmit(&huart4, (uint8_t*) "\x1B", 1, 100); // Invio tasto ESC per sbloccarlo
			sms_phone_idx++;
			mdm_state = MDM_STATE_SMS_SETUP;
		}
		break;

	case MDM_STATE_SMS_WAIT:
		if (strstr((char*) mdm_rx_buf, "+CMGS:") != NULL
				|| strstr((char*) mdm_rx_buf, "OK") != NULL) {
			LOG_MDM("\r\n[MDM] >>> SMS SPEDITO CON SUCCESSO <<<\r\n");
			sms_phone_idx++; // Passa al prossimo numero in rubrica
			mdm_state = MDM_STATE_SMS_SETUP;
		} else if (strstr((char*) mdm_rx_buf, "ERROR") != NULL
				|| (HAL_GetTick() - mdm_timer > 60000)) {
			LOG_MDM(
					"\r\n[MDM] Errore o Timeout durante l'invio SMS in rete.\r\n");
			sms_phone_idx++; // Salta il numero e prova il prossimo
			mdm_state = MDM_STATE_SMS_SETUP;
		}

		static uint16_t last_len_sms = 0;
		if (strlen((char*) mdm_rx_buf) > last_len_sms) {
			HAL_UART_Transmit(&huart2, (uint8_t*) &mdm_rx_buf[last_len_sms],
					strlen((char*) mdm_rx_buf) - last_len_sms, 100);
			last_len_sms = strlen((char*) mdm_rx_buf);
		}
		if (mdm_state != MDM_STATE_SMS_WAIT)
			last_len_sms = 0;
		break;

	case MDM_STATE_HTTP_CONFIG:
		Invia_Comando_Modem("AT+QIDEACT=1\r");
		HAL_Delay(500);
		Svuota_Buffer_Modem();
		Invia_Comando_Modem("AT+QIACT=1\r");
		if (Attendi_Risposta_Modem("OK", "ERROR", 10000)) {
			if (ntp_sync_needed == 1 || forza_ntp_manuale == 1) {
				forza_ntp_manuale = 0;
				mdm_state = MDM_STATE_NTP_REQUEST;
			} else
				mdm_state = MDM_STATE_HTTP_CONFIG_2;
		} else {
			mdm_state = MDM_STATE_SHUTDOWN;
		}
		break;

	case MDM_STATE_NTP_REQUEST:
		LOG_MDM("\r\n[MDM] Richiesta ora esatta via NTP...\r\n");
		Svuota_Buffer_Modem();
		Invia_Comando_Modem("AT+CTZU=0\r");
		HAL_Delay(100);
		// Usiamo Google NTP che non viene mai bloccato dai gestori telefonici
		Svuota_Buffer_Modem();
		Invia_Comando_Modem("AT+QNTP=1,\"216.239.35.0\"\r"); // IP diretto Google NTP (zero DNS)
		mdm_timer = HAL_GetTick();
		mdm_state = MDM_STATE_NTP_WAIT;
		break;


	case MDM_STATE_NTP_WAIT:

		// --- INIZIO STAMPA DEBUG IN TEMPO REALE ---
	{
			static uint16_t last_len_ntp = 0;
			uint16_t len_now = strlen((char*) mdm_rx_buf);
			if (len_now > last_len_ntp) {
				HAL_UART_Transmit(&huart2, (uint8_t*) &mdm_rx_buf[last_len_ntp],
						len_now - last_len_ntp, 100);
				last_len_ntp = len_now;
			}
			if (mdm_state != MDM_STATE_NTP_WAIT)
				last_len_ntp = 0;
		}
		// --- FINE STAMPA DEBUG ---

		if (strstr((char*) mdm_rx_buf, "+QNTP: 0") != NULL
				|| strstr((char*) mdm_rx_buf, "+QNTP: 1") != NULL) {
			Svuota_Buffer_Modem();
			Invia_Comando_Modem("AT+CCLK?\r");
			HAL_Delay(300);
			if (strlen((char*) mdm_rx_buf) > 10) {
				Sincronizza_RTC_da_NTP((char*) mdm_rx_buf, &last_sync_day);
				ntp_sync_needed = 0;
			}
			if (sys_cfg.protocollo_invio == 1)
				mdm_state = MDM_STATE_STREAMING;
			else
				mdm_state = MDM_STATE_HTTP_CONFIG_2;
		}
		// AUMENTATO A 15 SECONDI (Le reti cellulari sono lente a risolvere il DNS)
		if (HAL_GetTick() - mdm_timer > 15000) {
			LOG_MDM(
					"\r\n[MDM] Timeout NTP. Uso orologio interno e procedo.\r\n");
			if (sys_cfg.protocollo_invio == 1)
				mdm_state = MDM_STATE_STREAMING;
			else
				mdm_state = MDM_STATE_HTTP_CONFIG_2;
		}
		break;

	case MDM_STATE_HTTP_CONFIG_2:

			if (sys_cfg.protocollo_invio == 1) {
				mdm_state = MDM_STATE_STREAMING;
				break;
			}

			Svuota_Buffer_Modem();
			Invia_Comando_Modem("AT+QHTTPCFG=\"requestheader\",1\r");
			Attendi_Risposta_Modem("OK", "ERROR", 2000);

			// --- AGGIUNTA PER NB-IOT: Leghiamo l'HTTP al profilo Internet 1 ---
			Svuota_Buffer_Modem();
			Invia_Comando_Modem("AT+QHTTPCFG=\"contextid\",1\r");
			Attendi_Risposta_Modem("OK", "ERROR", 2000);
			// ------------------------------------------------------------------

			Svuota_Buffer_Modem();
						Invia_Comando_Modem("AT+QSSLCFG=\"sslversion\",1,4\r");
						Attendi_Risposta_Modem("OK", "ERROR", 2000);
						Svuota_Buffer_Modem();
						Invia_Comando_Modem("AT+QSSLCFG=\"seclevel\",1,0\r");
						Attendi_Risposta_Modem("OK", "ERROR", 2000);

						// ---> INIZIO INSERIMENTO: Abilita SNI obbligatorio per Ngrok <---
						Svuota_Buffer_Modem();
						Invia_Comando_Modem("AT+QSSLCFG=\"sni\",1,1\r");
						Attendi_Risposta_Modem("OK", "ERROR", 2000);
						// ---> FINE INSERIMENTO <---

						Svuota_Buffer_Modem();
						Invia_Comando_Modem("AT+QHTTPCFG=\"sslctxid\",1\r");
						Attendi_Risposta_Modem("OK", "ERROR", 2000);

			// Passiamo direttamente allo streaming, l'URL lo costruiamo di là!
			mdm_state = MDM_STATE_STREAMING;
			break;

	case MDM_STATE_STREAMING: {
		mdm_bloccato_errore_fatale = 1;
			static char body[30000];
			static char headers[512];
			static char payload[31000];
			static char dbg_msg[128];
			memset(body, 0, sizeof(body));
			memset(headers, 0, sizeof(headers));
			memset(payload, 0, sizeof(payload));

			uint32_t write_ptr = FRAM_Read32(0x00);
			uint32_t read_ptr = (target_server == 1) ? FRAM_Read32(0x10) : FRAM_Read32(0x14);

			if (write_ptr < W25Q_LOG_START_ADDR) write_ptr = W25Q_LOG_START_ADDR;
			if (read_ptr < W25Q_LOG_START_ADDR) read_ptr = W25Q_LOG_START_ADDR;

			W25Q_PrendiBus();
			pending_records_count = 0;
			while (read_ptr != write_ptr && pending_records_count < max_records_per_payload) {
				LogRecord rec;
				W25Q_ReadData(read_ptr, (uint8_t*) &rec, sizeof(LogRecord));
				if (rec.timestamp != 0xFFFFFFFF && rec.timestamp >= 1704067200) {
					pending_records_addr[pending_records_count] = read_ptr;
					pending_records_count++;
				}
				read_ptr += sizeof(LogRecord);
				if (read_ptr >= W25Q_MAX_ADDRESS) read_ptr = W25Q_LOG_START_ADDR;
			}
			W25Q_RilasciaBus();

			mdm_bloccato_errore_fatale = 0; // <--- SBLOCCA SEMPRE IL SEMAFORO SE ESCE CON BREAK!

			if (pending_records_count == 0) {
				if (target_server == 1 && sys_cfg.server2_en == 1) {
					uint32_t r2 = FRAM_Read32(0x14);
					if (r2 < W25Q_LOG_START_ADDR || r2 > W25Q_MAX_ADDRESS) { r2 = write_ptr; FRAM_Write32(0x14, r2); }

					if (r2 != write_ptr) {
						target_server = 2;
						LOG_MDM("\r\n[MDM] Coda Server 1 aggiornata. Inizio travaso su SECONDO SERVER...\r\n");
						mdm_state = MDM_STATE_HTTP_CONFIG_2;
						break;
					}
				}

				if (sys_cfg.protocollo_invio == 1 && target_server == 1) {
					LOG_MDM("\r\n[MDM] Nessun nuovo dato MQTT da inviare.\r\n");
					mdm_state = MDM_STATE_HTTP_DOWNLINK;
					break;
				} else if (flag_invia_report == 0 && flag_invia_fw_only == 0 && flag_invia_mnf == 0 && flag_invia_caffe == 0 && !(target_server == 2 && s2_invia_report == 1)) {
					LOG_MDM("\r\n[MDM] Tutte le code aggiornate. Nessun nuovo dato da inviare.\r\n");
					mdm_state = MDM_STATE_HTTP_DOWNLINK;
					break;
				}
			}

			if (sys_cfg.protocollo_invio == 1 && target_server == 1) {
				mdm_state = MDM_STATE_MQTT_OPEN;
				break;
			}

			W25Q_PrendiBus();
			if (target_server == 1) {
				LOG_MDM("\r\n[MDM] Costruzione array JSON Ubidots (Server 1)...\r\n");
				strcat(body, "{");
				int primo_elemento = 1;

				if (pending_records_count > 0) {
					for (int c = 0; c < 4; c++) {
						if (sys_cfg.canali_A[c].enabled == 1) {
							if (!primo_elemento) strcat(body, ",");
							sprintf(cmd_buf, "\"A%d\": [", c + 1);
							strcat(body, cmd_buf);
							for (int i = 0; i < pending_records_count; i++) {
								LogRecord rec;
								W25Q_ReadData(pending_records_addr[i], (uint8_t*) &rec, sizeof(LogRecord));
								sprintf(cmd_buf, "{\"value\":%.3f, \"timestamp\":%lu000}%s", rec.analogici[c], rec.timestamp, (i < pending_records_count - 1) ? "," : "");
								strcat(body, cmd_buf);
							}
							strcat(body, "]");
							primo_elemento = 0;
						}
					}

					for (int c = 0; c < 6; c++) {
						if (sys_cfg.canali_D[c].modo == 1) {
							if (!primo_elemento) strcat(body, ",");
							sprintf(cmd_buf, "\"D%d_tot_P\": [", c + 1);
							strcat(body, cmd_buf);
							for (int i = 0; i < pending_records_count; i++) {
								LogRecord rec;
								W25Q_ReadData(pending_records_addr[i], (uint8_t*) &rec, sizeof(LogRecord));
								float peso = sys_cfg.canali_D[c].peso_impulso != 0 ? sys_cfg.canali_D[c].peso_impulso : 1.0f;
								float molt = sys_cfg.canali_D[c].molt_tot != 0 ? sys_cfg.canali_D[c].molt_tot : 1.0f;
								float val = (float) rec.totalizzatore[c] * peso * molt;
								sprintf(cmd_buf, "{\"value\":%.3f, \"timestamp\":%lu000}%s", val, rec.timestamp, (i < pending_records_count - 1) ? "," : "");
								strcat(body, cmd_buf);
							}
							strcat(body, "],");

							sprintf(cmd_buf, "\"D%d_tot_N\": [", c + 1);
							strcat(body, cmd_buf);
							for (int i = 0; i < pending_records_count; i++) {
								LogRecord rec;
								W25Q_ReadData(pending_records_addr[i], (uint8_t*) &rec, sizeof(LogRecord));
								float peso = sys_cfg.canali_D[c].peso_impulso != 0 ? sys_cfg.canali_D[c].peso_impulso : 1.0f;
								float molt = sys_cfg.canali_D[c].molt_tot != 0 ? sys_cfg.canali_D[c].molt_tot : 1.0f;
								float val_neg = (float) rec.totalizzatore_neg[c] * peso * molt;
								sprintf(cmd_buf, "{\"value\":%.3f, \"timestamp\":%lu000}%s", val_neg, rec.timestamp, (i < pending_records_count - 1) ? "," : "");
								strcat(body, cmd_buf);
							}
							strcat(body, "],");

							sprintf(cmd_buf, "\"D%d_portata\": [", c + 1);
							strcat(body, cmd_buf);
							for (int i = 0; i < pending_records_count; i++) {
								LogRecord rec;
								W25Q_ReadData(pending_records_addr[i], (uint8_t*) &rec, sizeof(LogRecord));
								float portata_netta = rec.portata[c] - rec.portata_neg[c];
								sprintf(cmd_buf, "{\"value\":%.3f, \"timestamp\":%lu000}%s", portata_netta, rec.timestamp, (i < pending_records_count - 1) ? "," : "");
								strcat(body, cmd_buf);
							}
							strcat(body, "]");
							primo_elemento = 0;

						} else if (sys_cfg.canali_D[c].modo == 2) {
							if (!primo_elemento) strcat(body, ",");
							sprintf(cmd_buf, "\"D%d_stato\": [", c + 1);
							strcat(body, cmd_buf);
							for (int i = 0; i < pending_records_count; i++) {
								LogRecord rec;
								W25Q_ReadData(pending_records_addr[i], (uint8_t*) &rec, sizeof(LogRecord));
								float val = (rec.digital_state & (1 << c)) ? 1.0f : 0.0f;
								sprintf(cmd_buf, "{\"value\":%.0f, \"timestamp\":%lu000}%s", val, rec.timestamp, (i < pending_records_count - 1) ? "," : "");
								strcat(body, cmd_buf);
							}
							strcat(body, "]");
							primo_elemento = 0;
						}
					}

					for (int c = 0; c < 32; c++) {
						if (sys_cfg.canali_M[c].enabled == 1) {
							if (!primo_elemento) strcat(body, ",");
							sprintf(cmd_buf, "\"M%d\": [", c + 1);
							strcat(body, cmd_buf);
							for (int i = 0; i < pending_records_count; i++) {
								LogRecord rec;
								W25Q_ReadData(pending_records_addr[i], (uint8_t*) &rec, sizeof(LogRecord));
								sprintf(cmd_buf, "{\"value\":%.3f, \"timestamp\":%lu000}%s", rec.modbus[c], rec.timestamp, (i < pending_records_count - 1) ? "," : "");
								strcat(body, cmd_buf);
							}
							strcat(body, "]");
							primo_elemento = 0;
						}
					}

					if (sys_cfg.math_en == 1 || sys_cfg.av_en == 1 || sys_cfg.av_en == 2) {
						if (!primo_elemento) strcat(body, ",");
						strcat(body, "\"math_prt\": [");
						for (int i = 0; i < pending_records_count; i++) {
							LogRecord rec;
							W25Q_ReadData(pending_records_addr[i], (uint8_t*) &rec, sizeof(LogRecord));
							sprintf(cmd_buf, "{\"value\":%.3f, \"timestamp\":%lu000}%s", rec.math_portata, rec.timestamp, (i < pending_records_count - 1) ? "," : "");
							strcat(body, cmd_buf);
						}
						strcat(body, "],\"math_tot\": [");
						for (int i = 0; i < pending_records_count; i++) {
							LogRecord rec;
							W25Q_ReadData(pending_records_addr[i], (uint8_t*) &rec, sizeof(LogRecord));
							sprintf(cmd_buf, "{\"value\":%.3f, \"timestamp\":%lu000}%s", rec.math_tot, rec.timestamp, (i < pending_records_count - 1) ? "," : "");
							strcat(body, cmd_buf);
						}
						strcat(body, "]");
						primo_elemento = 0;
					}
				}

				if (flag_invia_mnf == 1) {
					flag_invia_mnf = 0;
					for (int c = 0; c < 4; c++) {
						if (sys_cfg.canali_A[c].enabled && sys_cfg.mnf_mask_A[c] == 1 && mnf_min_A[c] != 99999.0f) {
							if (!primo_elemento) strcat(body, ",");
							sprintf(cmd_buf, "\"mnf_a%d\": [{\"value\":%.3f}]", c + 1, mnf_min_A[c]);
							strcat(body, cmd_buf);
							primo_elemento = 0;
						}
					}
					for (int c = 0; c < 6; c++) {
						if (sys_cfg.canali_D[c].modo == 1 && sys_cfg.mnf_mask_D[c] == 1 && mnf_min_D[c] != 99999.0f) {
							if (!primo_elemento) strcat(body, ",");
							sprintf(cmd_buf, "\"mnf_d%d\": [{\"value\":%.3f}]", c + 1, mnf_min_D[c]);
							strcat(body, cmd_buf);
							primo_elemento = 0;
						}
					}
					if ((sys_cfg.math_en == 1 || sys_cfg.av_en == 1 || sys_cfg.av_en == 2) && sys_cfg.mnf_mask_math == 1 && mnf_min_math != 99999.0f) {
						if (!primo_elemento) strcat(body, ",");
						sprintf(cmd_buf, "\"mnf_math\": [{\"value\":%.3f}]", mnf_min_math);
						strcat(body, cmd_buf);
						primo_elemento = 0;
					}
					for (int c = 0; c < 32; c++) {
						if (sys_cfg.canali_M[c].enabled && sys_cfg.mnf_mask_M[c] == 1 && mnf_min_M[c] != 99999.0f) {
							if (!primo_elemento) strcat(body, ",");
							sprintf(cmd_buf, "\"mnf_m%d\": [{\"value\":%.3f}]", c + 1, mnf_min_M[c]);
							strcat(body, cmd_buf);
							primo_elemento = 0;
						}
					}
					LOG_MDM("[MDM] Dati MNF aggiunti al payload JSON!\r\n");
				}

				if (flag_invia_caffe == 1) {
					flag_invia_caffe = 0;
					if (!primo_elemento) strcat(body, ",");
					strcat(body, "\"modo_caffe\": 1");
					primo_elemento = 0;
					LOG_MDM("[MDM] Flag Modo Caffe aggiunto al payload!\r\n");
				}

				if (flag_invia_fw_only == 1) {
					flag_invia_fw_only = 0;
					if (sys_cfg.server2_en == 1) s2_invia_report = 1;
					if (!primo_elemento) strcat(body, ",");
					sprintf(cmd_buf, "\"fw_stm\":{\"value\":%.1f},\"fw_esp\":{\"value\":%.1f}", FW_VER_STM, FW_VER_ESP);
					strcat(body, cmd_buf);
					primo_elemento = 0;
				} else {
					if (flag_invia_report == 1) {
						flag_invia_report = 0;
						if (sys_cfg.server2_en == 1) s2_invia_report = 1;
						char config_str[4000] = { 0 };
						Genera_Stringa_Configurazione(config_str);
						if (!primo_elemento) strcat(body, ",");
						strcat(body, config_str);
						primo_elemento = 0;
					}

					if (!primo_elemento) strcat(body, ",");
					sprintf(cmd_buf, "\"vbat_main\": [{\"value\": %.3f}],\"vbat_int\": [{\"value\": %.3f}]", current_log.vbat_main, current_log.vbat_int);
					strcat(body, cmd_buf);
					primo_elemento = 0;
				}

				strcat(body, "}");



			} else {
				// =======================================================
				// COSTRUZIONE JSON ARRAY STORICO (Server 2)
				// =======================================================
				LOG_MDM("\r\n[MDM] Costruzione JSON Array Custom (Server 2)...\r\n");
				strcat(body, "["); // INIZIA UN ARRAY JSON (Parentesi Quadra)

				if (pending_records_count > 0) {
					// Cicliamo su TUTTI i record in memoria, non solo l'ultimo!
											for (int i = 0; i < pending_records_count; i++) {
												LogRecord rec;
												W25Q_ReadData(pending_records_addr[i], (uint8_t*) &rec, sizeof(LogRecord));

												strcat(body, "{"); // Inizia il singolo pacchetto

												// MODIFICA THINGSBOARD: la chiave si chiama "ts" (con 000 finale) e apre "values"
												sprintf(cmd_buf, "\"ts\":%lu000,\"values\":{\"device\":\"%s\"", rec.timestamp, device_label);
												strcat(body, cmd_buf);

												for(int c=0; c<4; c++) {
													if(sys_cfg.canali_A[c].enabled) {
														sprintf(cmd_buf, ",\"a%d\":%.3f", c+1, rec.analogici[c]);
														strcat(body, cmd_buf);
													}
												}
												for(int c=0; c<6; c++) {
													if(sys_cfg.canali_D[c].modo == 1) {
														float peso = sys_cfg.canali_D[c].peso_impulso != 0 ? sys_cfg.canali_D[c].peso_impulso : 1.0f;
														float molt = sys_cfg.canali_D[c].molt_tot != 0 ? sys_cfg.canali_D[c].molt_tot : 1.0f;
														float tot_p = (float)rec.totalizzatore[c] * peso * molt;
														float port = rec.portata[c] - rec.portata_neg[c];
														sprintf(cmd_buf, ",\"d%d_tot\":%.3f,\"d%d_prt\":%.3f", c+1, tot_p, c+1, port);
														strcat(body, cmd_buf);
													} else if(sys_cfg.canali_D[c].modo == 2) {
														sprintf(cmd_buf, ",\"d%d_st\":%d", c+1, (rec.digital_state & (1 << c)) ? 1 : 0);
														strcat(body, cmd_buf);
													}
												}
												for(int c=0; c<32; c++) {
													if(sys_cfg.canali_M[c].enabled) {
														sprintf(cmd_buf, ",\"m%d\":%.3f", c+1, rec.modbus[c]);
														strcat(body, cmd_buf);
													}
												}
												if(sys_cfg.math_en == 1 || sys_cfg.av_en == 1 || sys_cfg.av_en == 2) {
													sprintf(cmd_buf, ",\"math_prt\":%.3f,\"math_tot\":%.3f", rec.math_portata, rec.math_tot);
													strcat(body, cmd_buf);
												}
												sprintf(cmd_buf, ",\"vmain\":%.3f,\"vint\":%.3f,\"vrtc\":%.3f", rec.vbat_main, rec.vbat_int, rec.vbat);
												strcat(body, cmd_buf);

												if (s2_invia_report == 1 && i == (pending_records_count - 1)) {
												    s2_invia_report = 0;
												    sprintf(cmd_buf, ",\"fw_stm\":%.1f,\"fw_esp\":%.1f", FW_VER_STM, FW_VER_ESP);
												    strcat(body, cmd_buf);
												}

												strcat(body, "}}");

												if (i < pending_records_count - 1) {
												    strcat(body, ",");
												}
												} // <-- Chiude il ciclo FOR
				} else if (s2_invia_report == 1) {
																    s2_invia_report = 0;
																    uint32_t now_ep = rtc_to_epoch(sD.Year, sD.Month, sD.Date, sT.Hours, sT.Minutes, sT.Seconds);
																    sprintf(cmd_buf, "{\"ts\":%lu000,\"values\":{\"fw_stm\":%.1f,\"fw_esp\":%.1f}}",
																            now_ep, FW_VER_STM, FW_VER_ESP);
																    strcat(body, cmd_buf);
																} // <-- Chiude l'if (pending_records_count > 0)

																strcat(body, "]");
															} // <-- Chiude il grande "else" del Server 2

															W25Q_RilasciaBus();

			LOG_MDM("[MDM] Generazione Headers HTTP...\r\n");
			char host_temp[64] = { 0 };
			char path_temp[128];

			char *curr_ip_str = (target_server == 2) ? sys_cfg.ip_server2 : sys_cfg.ip_server;
			char *curr_api_key = (target_server == 2) ? sys_cfg.api_key2 : sys_cfg.api_key;
			uint16_t curr_port = (target_server == 2) ? sys_cfg.porta_server2 : sys_cfg.porta_server;

			char *start_host = strstr(curr_ip_str, "://");
			if (start_host != NULL) start_host += 3;
			else start_host = curr_ip_str;

			char *end_host = strchr(start_host, '/');

			if (end_host != NULL) {
				strncpy(host_temp, start_host, end_host - start_host);
				strcpy(path_temp, end_host);
			} else {
				strcpy(host_temp, start_host);
				strcpy(path_temp, "/");
			}

			if (target_server == 1) {
				sprintf(path_temp, "/api/v1.6/devices/%s", device_label);
			}

			char url_post[256];
			if (curr_port == 443) {
				sprintf(url_post, "https://%s%s", host_temp, path_temp);
			} else {
				sprintf(url_post, "http://%s%s", host_temp, path_temp);
			}

			Svuota_Buffer_Modem();
			sprintf(cmd_buf, "AT+QHTTPURL=%d,80\r", strlen(url_post));
			Invia_Comando_Modem(cmd_buf);

			if (Attendi_Risposta_Modem("CONNECT", "ERROR", 5000)) {
				Svuota_Buffer_Modem();
				HAL_UART_Transmit(&huart4, (uint8_t*) url_post, strlen(url_post), 1000);
				if (!Attendi_Risposta_Modem("OK", "ERROR", 5000)) {
					mdm_state = MDM_STATE_SHUTDOWN;
					break;
				}
			} else {
				mdm_state = MDM_STATE_SHUTDOWN;
				break;
			}

			sprintf(headers, "POST %s HTTP/1.1\r\n", path_temp);
			sprintf(cmd_buf, "Host: %s\r\n", host_temp);
			strcat(headers, cmd_buf);

			if (target_server == 1) {
				sprintf(cmd_buf, "X-Auth-Token: %s\r\n", curr_api_key);
				strcat(headers, cmd_buf);
			} else {
				if (strlen(curr_api_key) > 2) {
					sprintf(cmd_buf, "Authorization: Bearer %s\r\n", curr_api_key);
					strcat(headers, cmd_buf);
				}
				strcat(headers, "ngrok-skip-browser-warning: true\r\n");
			}

			strcat(headers, "Content-Type: application/json\r\n");
			//strcat(headers, "Connection: close\r\n");
			strcat(headers, "Connection: keep-alive\r\n");

			sprintf(cmd_buf, "Content-Length: %d\r\n\r\n", strlen(body));
			strcat(headers, cmd_buf);

			strcpy(payload, headers);
			strcat(payload, body);
			int payload_len = strlen(payload);

			sprintf(dbg_msg, "[MDM] Payload Server %d pronto: %d bytes. POST...\r\n", target_server, payload_len);
			LOG_MDM(dbg_msg);

			if (target_server == 1 || target_server == 2) {
				char dbg_srv[64];
				sprintf(dbg_srv, "\r\n[DEBUG] JSON INVIATO (SERVER %d):\r\n", target_server);
				HAL_UART_Transmit(&huart2, (uint8_t*) dbg_srv, strlen(dbg_srv), 100);
				HAL_UART_Transmit(&huart3, (uint8_t*) dbg_srv, strlen(dbg_srv), 100);

				HAL_UART_Transmit(&huart2, (uint8_t*) headers, strlen(headers), 500);
				HAL_UART_Transmit(&huart3, (uint8_t*) headers, strlen(headers), 500);

				HAL_UART_Transmit(&huart2, (uint8_t*) body, strlen(body), 2000);
				HAL_UART_Transmit(&huart3, (uint8_t*) body, strlen(body), 2000);

				HAL_UART_Transmit(&huart2, (uint8_t*) "\r\n", 2, 100);
				HAL_UART_Transmit(&huart3, (uint8_t*) "\r\n", 2, 100);
			}

			Svuota_Buffer_Modem();
			sprintf(cmd_buf, "AT+QHTTPPOST=%d,120,120\r", payload_len);
			Invia_Comando_Modem(cmd_buf);
			mdm_bloccato_errore_fatale = 0; // Via libera!

			LOG_MDM("[MDM] Attesa apertura canale dati HTTP (max 120s)...\r\n");
			uint8_t esito_post = Attendi_Risposta_Modem("CONNECT", "ERROR", 120000);

			if (esito_post == 1) {
				LOG_MDM("[MDM] Permesso accordato! Trasferimento fisico dati...\r\n");
				Svuota_Buffer_Modem();
				HAL_UART_Transmit(&huart4, (uint8_t*) payload, payload_len, 30000);
				LOG_MDM("\r\n[MDM->] (Dati trasmessi. In attesa di conferma server...)\r\n");
				mdm_timer = adesso;
				mdm_state = MDM_STATE_WAIT_REPLY;
			} else {
				tentativi_invio_falliti++;
				if (tentativi_invio_falliti < 3) {
					LOG_MDM("\r\n[MDM] TIMEOUT POST. Riprovo il ciclo...\r\n");
					richiesta_invio_dati = 1;
				} else {
					LOG_MDM("\r\n[MDM] FALLITO 3 VOLTE. Rinuncio.\r\n");
					tentativi_invio_falliti = 0;

					if (target_server == 2) {
						LOG_MDM("[MDM] Server 2 morto. Avanzo la coda per non bloccare il Server 1!\r\n");
						target_server = 1;
						if (pending_records_count > 0) {
							uint32_t new_read_ptr = pending_records_addr[pending_records_count - 1] + sizeof(LogRecord);
							if (new_read_ptr >= W25Q_MAX_ADDRESS) new_read_ptr = W25Q_LOG_START_ADDR;
							FRAM_Write32(0x10, new_read_ptr);
						}
					}
				}
				mdm_state = MDM_STATE_SHUTDOWN;
			}
		}
		break;

	case MDM_STATE_WAIT_REPLY:
			if (strstr((char*) mdm_rx_buf, ",200") != NULL || strstr((char*) mdm_rx_buf, ",201") != NULL) {
				LOG_MDM("\r\n[MDM] >>> SUCCESSO! Dati salvati sul Server. <<<\r\n");
				HAL_Delay(500);
				Svuota_Buffer_Modem();
				tentativi_invio_falliti = 0;

				// --- AVANZAMENTO DEL PUNTATORE SPECIFICO DEL SERVER! ---
				if (pending_records_count > 0) {
					uint32_t new_read_ptr = pending_records_addr[pending_records_count - 1] + sizeof(LogRecord);
					if (new_read_ptr >= W25Q_MAX_ADDRESS) new_read_ptr = W25Q_LOG_START_ADDR;

					if (target_server == 1) FRAM_Write32(0x10, new_read_ptr);
					else FRAM_Write32(0x14, new_read_ptr);
				}

				uint32_t w_ptr = FRAM_Read32(0x00);
				uint32_t r_ptr = (target_server == 1) ? FRAM_Read32(0x10) : FRAM_Read32(0x14);

				if (r_ptr != w_ptr) {
					LOG_MDM("[MDM] Dati in coda. Preparo il prossimo blocco (Connessione Mantenuta!)...\r\n");
					mdm_timer = HAL_GetTick();
					mdm_state = MDM_STATE_STREAMING;
				} else {
					// IL SERVER CORRENTE HA FINITO!
					if (target_server == 1 && sys_cfg.server2_en == 1) {
											uint32_t r2 = FRAM_Read32(0x14);
											if (r2 < W25Q_LOG_START_ADDR || r2 > W25Q_MAX_ADDRESS) { r2 = w_ptr; FRAM_Write32(0x14, r2); }

											if (r2 != w_ptr || s2_invia_report == 1) {
												target_server = 2;
												LOG_MDM("\r\n[MDM] Server 1 Completato! Inizio travaso su SECONDO SERVER...\r\n");

												// --- SGANCIO SESSIONE UBIDOTS ---
												//Svuota_Buffer_Modem();
												//Invia_Comando_Modem("AT+QHTTPSTOP\r");
												//Attendi_Risposta_Modem("OK", "ERROR", 2000);
												// --------------------------------

												mdm_timer = HAL_GetTick();
												mdm_state = MDM_STATE_HTTP_CONFIG_2;
												break;
											}
										}

					LOG_MDM("[MDM] Tutte le code svuotate! Controllo posta in arrivo...\r\n");
					if (attesa_multi_comando == 1) {
						LOG_MDM("\r\n[MDM] *** PAUSA 10 SECONDI *** Attendo eventuali nuovi comandi dal cruscotto...\r\n");
						HAL_Delay(10000);
						attesa_multi_comando = 0;
					}
					mdm_timer = HAL_GetTick();
					mdm_state = MDM_STATE_HTTP_DOWNLINK;
				}
				break;
			} else if (strstr((char*) mdm_rx_buf, ",400") != NULL || strstr((char*) mdm_rx_buf, ",401") != NULL || strstr((char*) mdm_rx_buf, ",403") != NULL || strstr((char*) mdm_rx_buf, ",404") != NULL || strstr((char*) mdm_rx_buf, "+CME ERROR") != NULL) {
				char err_msg[128];
				int code = 0;
				if (strstr((char*) mdm_rx_buf, ",400")) code = 400;
				else if (strstr((char*) mdm_rx_buf, ",401")) code = 401;
				else if (strstr((char*) mdm_rx_buf, ",403")) code = 403;
				else if (strstr((char*) mdm_rx_buf, ",404")) code = 404;
				else if (strstr((char*) mdm_rx_buf, "+CME")) code = 711;
				else code = 500;

				tentativi_invio_falliti++;
				if (tentativi_invio_falliti < 3) {
					sprintf(err_msg, "\r\n[MDM] RIFIUTO SERVER %d (Cod %d). Tentativo %d di 3. Riprovo...\r\n", target_server, code, tentativi_invio_falliti);
					LOG_MDM(err_msg);
					richiesta_invio_dati = 1;
				} else {
					sprintf(err_msg, "\r\n[MDM] SERVER %d FALLITO 3 VOLTE (Cod %d). Avanzo la sua coda per evitare stalli!\r\n", target_server, code);
					LOG_MDM(err_msg);
					tentativi_invio_falliti = 0;

					// AVANZA IL PUNTATORE DEL SERVER FALLITO PER NON BLOCCARE LA MACCHINA
					if (pending_records_count > 0) {
						uint32_t new_read_ptr = pending_records_addr[pending_records_count - 1] + sizeof(LogRecord);
						if (new_read_ptr >= W25Q_MAX_ADDRESS) new_read_ptr = W25Q_LOG_START_ADDR;

						if (target_server == 1) FRAM_Write32(0x10, new_read_ptr);
						else FRAM_Write32(0x14, new_read_ptr);
					}
				}
				mdm_state = MDM_STATE_SHUTDOWN;
			} else if (strstr((char*) mdm_rx_buf, "ERROR") != NULL) {
				tentativi_invio_falliti++;
				if (tentativi_invio_falliti < 3) {
					LOG_MDM("\r\n[MDM] Errore rete. Tentativo fallito, riprovo...\r\n");
					richiesta_invio_dati = 1;
				} else {
					LOG_MDM("\r\n[MDM] Errore rete ripetuto 3 volte. Avanzo la coda!\r\n");
					tentativi_invio_falliti = 0;

					if (pending_records_count > 0) {
						uint32_t new_read_ptr = pending_records_addr[pending_records_count - 1] + sizeof(LogRecord);
						if (new_read_ptr >= W25Q_MAX_ADDRESS) new_read_ptr = W25Q_LOG_START_ADDR;

						if (target_server == 1) FRAM_Write32(0x10, new_read_ptr);
						else FRAM_Write32(0x14, new_read_ptr);
					}
				}
				mdm_state = MDM_STATE_SHUTDOWN;
			}

			static uint16_t last_len = 0;
						uint16_t len_now = strlen((char*) mdm_rx_buf);
						if (len_now > last_len) {
							HAL_UART_Transmit(&huart2, (uint8_t*) &mdm_rx_buf[last_len], len_now - last_len, 100);
							HAL_UART_Transmit(&huart3, (uint8_t*) &mdm_rx_buf[last_len], len_now - last_len, 100);
							last_len = len_now;
						}

			if (adesso - mdm_timer > 125000) {
				LOG_MDM("\r\n[MDM] Timeout risposta server!\r\n");
				tentativi_invio_falliti++;
				if (tentativi_invio_falliti < 3) {
					richiesta_invio_dati = 1;
				} else {
					LOG_MDM("\r\n[MDM] TIMEOUT Ripetuto 3 volte. Avanzo la coda del Server!\r\n");
					tentativi_invio_falliti = 0;
					if (pending_records_count > 0) {
						uint32_t new_read_ptr = pending_records_addr[pending_records_count - 1] + sizeof(LogRecord);
						if (new_read_ptr >= W25Q_MAX_ADDRESS) new_read_ptr = W25Q_LOG_START_ADDR;

						if (target_server == 1) FRAM_Write32(0x10, new_read_ptr);
						else FRAM_Write32(0x14, new_read_ptr);
					}
				}
				last_len = 0;
				mdm_state = MDM_STATE_SHUTDOWN;
			}
			if (mdm_state != MDM_STATE_WAIT_REPLY)
				last_len = 0;
			break;

	case MDM_STATE_HTTP_DOWNLINK: {
		char host_temp[64] = { 0 };
		char path_temp[128];
		char *start_host = strstr(sys_cfg.ip_server, "://");

		if (start_host != NULL)
			start_host += 3;
		else
			start_host = sys_cfg.ip_server;
		char *end_host = strchr(start_host, '/');

		if (end_host != NULL) {
			strncpy(host_temp, start_host, end_host - start_host);
		} else {
			strcpy(host_temp, start_host);
		}

		// Forziamo il nostro nome univoco invincibile!
				sprintf(path_temp, "/api/v1.6/devices/%s", device_label);

				char url_downlink[256];
				// FIX: usiamo HTTPS se la porta è 443, altrimenti HTTP!
				if (sys_cfg.porta_server == 443) {
					sprintf(url_downlink, "https://%s%s/remote_cmd/values/?page_size=1", host_temp, path_temp);
				} else {
					sprintf(url_downlink, "http://%s%s/remote_cmd/values/?page_size=1", host_temp, path_temp);
				}
		char headers[512];
		sprintf(headers,
				"GET %s/remote_cmd/values/?page_size=1 HTTP/1.1\r\nHost: %s\r\nX-Auth-Token: %s\r\nConnection: close\r\n\r\n",
				path_temp, host_temp, sys_cfg.api_key);

		Svuota_Buffer_Modem();
		sprintf(cmd_buf, "AT+QHTTPURL=%d,80\r", strlen(url_downlink));
		Invia_Comando_Modem(cmd_buf);

		if (Attendi_Risposta_Modem("CONNECT", "ERROR", 5000)) {
			Svuota_Buffer_Modem();
			HAL_UART_Transmit(&huart4, (uint8_t*) url_downlink,
					strlen(url_downlink), 1000);
			if (Attendi_Risposta_Modem("OK", "ERROR", 5000)) {
				Svuota_Buffer_Modem();
						sprintf(cmd_buf, "AT+QHTTPGET=80,%d\r", strlen(headers));
						Invia_Comando_Modem(cmd_buf);

						// Aumentato anche qui a 80 secondi!
						if (Attendi_Risposta_Modem("CONNECT", "ERROR", 80000)) {
							HAL_UART_Transmit(&huart2,
									(uint8_t*) "\r\n[DEBUG] GET DOWNLINK INVIATO:\r\n",
									33, 100);
					HAL_UART_Transmit(&huart2, (uint8_t*) headers,
							strlen(headers), 1000);
					HAL_UART_Transmit(&huart2,
							(uint8_t*) "----------------------\r\n", 24, 100);

					Svuota_Buffer_Modem();
										HAL_UART_Transmit(&huart4, (uint8_t*) headers,
												strlen(headers), 1000);
										LOG_MDM("[MDM] Download comandi remoti in corso...\r\n");
										mdm_timer = HAL_GetTick(); // <--- MODIFICA 1: Usiamo il tempo reale, non quello vecchio!
										mdm_state = MDM_STATE_WAIT_DOWNLINK;
				} else {
					mdm_state = MDM_STATE_SHUTDOWN;
				}
			} else {
				mdm_state = MDM_STATE_SHUTDOWN;
			}
		} else {
			mdm_state = MDM_STATE_SHUTDOWN;
		}
	}
		break;

	case MDM_STATE_WAIT_DOWNLINK: {
			static uint16_t last_len_dw = 0;
			uint16_t len_now = strlen((char*) mdm_rx_buf);
			if (len_now > last_len_dw) {
				HAL_UART_Transmit(&huart2, (uint8_t*) &mdm_rx_buf[last_len_dw],
						len_now - last_len_dw, 100);
				HAL_UART_Transmit(&huart3, (uint8_t*) &mdm_rx_buf[last_len_dw],
						len_now - last_len_dw, 100);
				last_len_dw = len_now;
			}

		if (strstr((char*) mdm_rx_buf, "+QHTTPGET: 0,200") != NULL
				|| strstr((char*) mdm_rx_buf, "200 OK") != NULL) {
			last_len_dw = 0;
			Svuota_Buffer_Modem();
			Invia_Comando_Modem("AT+QHTTPREAD=80\r");
			if (Attendi_Risposta_Modem("CONNECT", "ERROR", 15000)) {

				// 1. Aspettiamo fino a 4 secondi che il modem finisca di scaricare TUTTO il JSON
				uint32_t t_down = HAL_GetTick();
				while ((HAL_GetTick() - t_down) < 4000) {
					HAL_IWDG_Refresh(&hiwdg);
					if (strstr((char*) mdm_rx_buf, "\r\nOK\r\n") != NULL)
						break; // Il modem ha finito
					HAL_Delay(10);
				}

				// 2. STAMPIAMO IL JSON A VIDEO!
				HAL_UART_Transmit(&huart2,
						(uint8_t*) "\r\n[MDM] >>> CONTENUTO SCARICATO DA UBIDOTS <<<\r\n",
						48, 100);
				HAL_UART_Transmit(&huart2, (uint8_t*) mdm_rx_buf,
						strlen((char*) mdm_rx_buf), 1000);
				HAL_UART_Transmit(&huart2,
						(uint8_t*) "\r\n--------------------------------------------\r\n",
						48, 100);

				if (strstr((char*) mdm_rx_buf, "\"results\": []") != NULL
						|| strstr((char*) mdm_rx_buf, "\"results\":[]") != NULL) {
					if (timer_fine_caffe > 0
							&& (HAL_GetTick() - timer_fine_caffe) < 300000) {
						LOG_MDM(
								"\r\n[MDM] Finestra Manutenzione attiva! Attendo 30s e rileggo i comandi...\r\n");

						// Pausa di 30 secondi a blocchetti di 1 secondo per "accarezzare il cane" (Watchdog) e non far riavviare l'STM32
						for (int w = 0; w < 30; w++) {
							HAL_Delay(1000);
							HAL_IWDG_Refresh(&hiwdg);
						}

						mdm_state = MDM_STATE_HTTP_DOWNLINK;
						break;
					} else {
						LOG_MDM(
								"\r\n[MDM] Nessun comando in coda. Finestra Manutenzione chiusa, vado a nanna.\r\n");
						timer_fine_caffe = 0;
					}
				} else {
					char *ts_ptr = strstr((char*) mdm_rx_buf, "\"timestamp\":");
					char *val_ptr = strstr((char*) mdm_rx_buf, "\"value\":");
					if (ts_ptr && val_ptr) {
						uint64_t ts = atoll(ts_ptr + 12);
						if (ts > sys_cfg.ultimo_cmd_eseguito) {
							sys_cfg.ultimo_cmd_eseguito = ts;
							float cmd_val = atof(val_ptr + 8);
							uint32_t code = (uint32_t) cmd_val;
							char log_msg[128];
							sprintf(log_msg,
									"\r\n[SYS] >>> COMANDO REMOTO: %lu <<<\r\n",
									code);
							LOG_MDM(log_msg);

							if (code == 9999) {
								Save_Config_To_FRAM();
								HAL_NVIC_SystemReset();
							} else if (code >= 1000 && code <= 1999) {
								sys_cfg.intervallo_invio_minuti = code - 1000;
							} else if (code >= 2000 && code <= 2999) {
								sys_cfg.intervallo_campionamento_ms = (code
										- 2000) * 60000;
							} else if (code >= 3000 && code <= 3999) {
								int c = ((code / 100) % 10) - 1;
								if (c >= 0 && c <= 3) {
									sys_cfg.canali_A[c].enabled = (code / 10)
											% 10;
									sys_cfg.canali_A[c].tipo = code % 10;
									Applica_Stato_Sensori();
								}
							} else if (code >= 40000 && code <= 49999) {
								int c = ((code / 1000) % 10) - 1;
								if (c >= 0 && c <= 3) {
									sys_cfg.canali_A[c].fondo_scala = cmd_val
											- 40000.0f - ((c + 1) * 1000.0f);
								}
							} else if (code >= 50000 && code <= 59999) {
								int c = ((code / 1000) % 10) - 1;
								int s = ((code / 100) % 10);
								if (c >= 0 && c <= 3) {
									float val = cmd_val - 50000.0f
											- ((c + 1) * 1000.0f)
											- (s * 100.0f);
									if (s == 1)
										val = -val;
									sys_cfg.canali_A[c].offset = val;
								}

							} else if (code >= 91000 && code <= 94999) {
							    // --- MOTORE WARMUP ANALOGICO DA REMOTO ---
							    int c = ((code / 1000) % 10) - 1; // Estrae il numero del canale (1, 2, 3 o 4)
							    if (c >= 0 && c <= 3) {
							        uint32_t base_comando = 90000 + ((c + 1) * 1000); // Ricalcola la base es. 91000
							        sys_cfg.canali_A[c].warmup_sec = code - base_comando;

							        char dbg_wa[128];
							        sprintf(dbg_wa, "\r\n[MDM] Warmup Canale A%d impostato a %d sec da remoto.\r\n", c + 1, sys_cfg.canali_A[c].warmup_sec);
							        LOG_MDM(dbg_wa);
							    }

							} else if (code >= 7001 && code <= 7006) {
								int ch = code - 7001;
								richiesta_reset_tot[ch] = 1;
								LOG_MDM(
										"\r\n[MDM] Comando Remoto: Reset Totalizzatore Fisico richiesto!\r\n");
							} else if (code == 7010) {
								richiesta_reset_math = 1;
								LOG_MDM(
										"\r\n[MDM] Comando Remoto: Reset Totalizzatore NETTO richiesto!\r\n");
							} else if (code >= 8000 && code < 8999) {
									// Se il codice non è 8000 (chiudi caffè) o 8005 (apri caffè)
									if (code != 8000 && code != 8005) {
										sys_cfg.mb_warmup_sec = code - 8000;
										LOG_MDM("\r\n[MDM] Warmup Modbus aggiornato da remoto.\r\n");
									}
							}

							// --- FOTA STM32 (Prefisso 10.000.000) ---
							else if (code >= 10000000 && code < 20000000) {
								uint32_t actual_size = code - 10000000;
								HAL_UART_Transmit(&huart2,
										(uint8_t*) "\r\n[SYS] FOTA STM32 RICHIESTO!\r\n",
										31, 100);
								Save_Config_To_FRAM();
								Scarica_Nuovo_Firmware_FOTA(actual_size);
								mdm_state = MDM_STATE_SHUTDOWN;
								last_len_dw = 0;
								break;
							}

							// --- FOTA ESP32 (Prefisso 20.000.000) ---
							else if (code >= 20000000 && code < 30000000) {
								uint32_t actual_size = code - 20000000;
								HAL_UART_Transmit(&huart2,
										(uint8_t*) "\r\n[SYS] FOTA ESP32 RICHIESTO!\r\n",
										31, 100);
								Save_Config_To_FRAM();
								if (Scarica_Firmware_ESP32(actual_size)) {
									FRAM_Write32(FRAM_FOTA_DONE_ADDR, FOTA_DONE_MAGIC); // Al riavvio forza invio conferma
									HAL_NVIC_SystemReset();
								}
								mdm_state = MDM_STATE_SHUTDOWN;
								last_len_dw = 0;
								break;
							}


							// --- FOTA CONFIGURAZIONE BINARIA (Prefisso 30.000.000) ---
							                            else if (code >= 30000000 && code < 40000000) {
							                                uint32_t actual_size = code - 30000000;
							                                HAL_UART_Transmit(&huart2,
							                                        (uint8_t*) "\r\n[SYS] FOTA CONFIG BINARIA RICHIESTO!\r\n",
							                                        40, 100);
							                                Save_Config_To_FRAM();
							                                Scarica_Configurazione_Binaria(actual_size);
							                            }

							else if (code == 8005) {
								timer_fine_caffe = HAL_GetTick();
								if (timer_fine_caffe == 0)
									timer_fine_caffe = 1;
								flag_invia_caffe = 1;
								LOG_MDM(
										"\r\n[MDM] Finestra Caffe 5 Minuti ATTIVATA!\r\n");
							} else if (code == 8000) {
								timer_fine_caffe = 0;
								LOG_MDM(
										"\r\n[MDM] Finestra Caffe CHIUSA manualmente. Buonanotte!\r\n");
							} else if (code >= 100000 && code <= 199999) {
								sys_cfg.math_mask_p = code - 100000;
								LOG_MDM(
										"\r\n[MDM] Maschera SORGENTI POSITIVE aggiornata.\r\n");
							} else if (code >= 200000 && code <= 299999) {
								sys_cfg.math_mask_n = code - 200000;
								LOG_MDM(
										"\r\n[MDM] Maschera SORGENTI NEGATIVE aggiornata.\r\n");
							} else if (code >= 300000 && code <= 399999) {
								uint32_t val = code - 300000;
								sys_cfg.mnf_abilitato = val / 10000;
								sys_cfg.mnf_ora_inizio = (val / 100) % 100;
								sys_cfg.mnf_ora_fine = val % 100;
								LOG_MDM(
										"\r\n[MDM] Orari MNF Notturno aggiornati.\r\n");
							} else if (code == 7050) {
															sys_cfg.math_en = 1;
															sys_cfg.av_en = 0; // Scudo: spegne il FLOW se accendi il Math
															LOG_MDM("\r\n[MDM] Motore Matematico ABILITATO.\r\n");
														} else if (code == 7051) {
															sys_cfg.math_en = 0;
															LOG_MDM("\r\n[MDM] Motore Matematico DISABILITATO.\r\n");
														} else if (code == 7060) {
															sys_cfg.av_en = 1;
															sys_cfg.math_en = 0; // Scudo: spegne il Math se accendi il FLOW
															LOG_MDM("\r\n[MDM] FLOW Area-Velocita' ABILITATO.\r\n");
														} else if (code == 7062) {
															sys_cfg.av_en = 2;
															sys_cfg.math_en = 0; // Scudo mutua esclusione
															LOG_MDM("\r\n[MDM] FLOW Stramazzi ABILITATO.\r\n");
														} else if (code == 7061) {
															sys_cfg.av_en = 0;
															LOG_MDM("\r\n[MDM] FLOW/Area-Velocita' DISABILITATO.\r\n");

						                                } else if (code == 7070) {
									                       sys_cfg.mqtt_retain = 0;
									                       LOG_MDM("\r\n[MDM] MQTT Retain DISABILITATO da remoto.\r\n");
								                        } else if (code == 7071) {
									                       sys_cfg.mqtt_retain = 1;
									                       LOG_MDM("\r\n[MDM] MQTT Retain ABILITATO da remoto.\r\n");

						// --- INNESTO DIMENSIONI FLOW DA REMOTO ---
								} else if (code >= 6000000 && code < 6100000) {
									sys_cfg.av_profilo = (uint8_t)(code - 6000000);
									LOG_MDM("\r\n[MDM] FLOW: Forma Geometria/Stramazzo aggiornata da remoto.\r\n");
								} else if (code >= 6100000 && code < 6200000) {
									sys_cfg.av_dim1 = (float)(code - 6100000) / 1000.0f;
									LOG_MDM("\r\n[MDM] FLOW: DIM 1 aggiornata da remoto.\r\n");
								} else if (code >= 6200000 && code < 6300000) {
									sys_cfg.av_dim2 = (float)(code - 6200000) / 1000.0f;
									LOG_MDM("\r\n[MDM] FLOW: DIM 2 aggiornata da remoto.\r\n");
								} else if (code >= 6300000 && code < 6400000) {
									sys_cfg.av_dim3 = (float)(code - 6300000) / 1000.0f;
									LOG_MDM("\r\n[MDM] FLOW: DIM 3 aggiornata da remoto.\r\n");
								} else if (code >= 6400000 && code < 6500000) {
									sys_cfg.av_dim4 = (float)(code - 6400000) / 1000.0f;
									LOG_MDM("\r\n[MDM] FLOW: DIM 4 (Altezza Max) aggiornata da remoto.\r\n");
								} else if (code >= 6500000 && code < 6600000) {
									sys_cfg.av_sens_off = (float)(code - 6500000) / 1000.0f;
									LOG_MDM("\r\n[MDM] FLOW: Offset Sensore aggiornato da remoto.\r\n");
								} else if (code >= 6600000 && code < 6700000) {
									sys_cfg.av_sludge = (float)(code - 6600000) / 1000.0f;
									LOG_MDM("\r\n[MDM] FLOW: Fango aggiornato da remoto.\r\n");
								} else if (code >= 6700000 && code < 6800000) {
									// Calibrazione: 67 + S (0=pos, 1=neg) + mm
									uint32_t val = code - 6700000;
									uint8_t segno = val / 10000;
									float mm = (float)(val % 10000) / 1000.0f;
									if (segno == 1) mm = -mm;
									sys_cfg.av_calib = mm;
									LOG_MDM("\r\n[MDM] FLOW: Calibrazione aggiornata da remoto.\r\n");


							// --- INNESTO CAMBIO UNITA' DI MISURA (PORTATA E VOLUME) ---
									} else if (code >= 6800000 && code < 6900000) {
										sys_cfg.av_unit = (uint8_t)(code - 6800000);
										LOG_MDM("\r\n[MDM] FLOW: Unita' di Portata aggiornata da remoto.\r\n");
									} else if (code >= 6900000 && code < 7000000) {
										uint8_t nuova_unita = (uint8_t)(code - 6900000);
										if (sys_cfg.av_tot_unit == 0 && nuova_unita == 1) {
											current_log.math_tot *= 1000.0;
											Salva_Tot_Live_FRAM();
										} else if (sys_cfg.av_tot_unit == 1 && nuova_unita == 0) {
											current_log.math_tot /= 1000.0;
											Salva_Tot_Live_FRAM();
										}
										sys_cfg.av_tot_unit = nuova_unita;
										LOG_MDM("\r\n[MDM] FLOW: Unita' di Volume aggiornata da remoto.\r\n");
									}

							if (timer_fine_caffe > 0 && code != 8000
									&& code != 8005) {
								timer_fine_caffe = HAL_GetTick();
								if (timer_fine_caffe == 0)
									timer_fine_caffe = 1;
								LOG_MDM(
										"\r\n[MDM] Comando ricevuto! Timer Caffe resettato: hai altri 5 minuti a disposizione.\r\n");
							}

							Save_Config_To_FRAM();
							Invia_Sync_a_ESP32();
							LOG_MDM(
									"\r\n[MDM] Comando eseguito! Inversione a U per inviare conferma...\r\n");
							target_server = 1;
							flag_invia_report = 1;

							attesa_multi_comando = 1;
							mdm_timer = HAL_GetTick();
							mdm_state = MDM_STATE_HTTP_CONFIG_2;
							last_len_dw = 0;
							break;
						} else {
							LOG_MDM(
									"[MDM] Comando gia eseguito in precedenza. Ignoro.\r\n");
						}
					} else {
											LOG_MDM("\r\n[MDM] Nessun comando valido trovato nel JSON.\r\n");
										}
									}
								}
								mdm_state = MDM_STATE_SHUTDOWN;
							} else if (strstr((char*) mdm_rx_buf, "+QHTTPGET: 0,404") != NULL) {
								LOG_MDM("\r\n[MDM] Nessun comando remoto presente (Errore 404). Ignoro.\r\n");
								last_len_dw = 0;
								mdm_state = MDM_STATE_SHUTDOWN;
							} else if (strstr((char*) mdm_rx_buf, "ERROR") != NULL || (HAL_GetTick() - mdm_timer > 80000)) {
								LOG_MDM("\r\n[MDM] Timeout lettura Downlink.\r\n");
								last_len_dw = 0;
								mdm_state = MDM_STATE_SHUTDOWN;
							}

							if (mdm_state != MDM_STATE_WAIT_DOWNLINK)
								last_len_dw = 0;
						}
							break;
		// ==============================================================
		// MODULO MQTT
		// ==============================================================
	case MDM_STATE_MQTT_OPEN:
		LOG_MDM("\r\n[MDM] Apertura connessione MQTT TCP...\r\n");
		sprintf(cmd_buf, "AT+QMTOPEN=0,\"%s\",%u\r", sys_cfg.ip_server,
				sys_cfg.porta_server);
		Svuota_Buffer_Modem();
		Invia_Comando_Modem(cmd_buf);
		mdm_timer = HAL_GetTick();
		mdm_state = MDM_STATE_MQTT_OPEN_WAIT;
		break;

	case MDM_STATE_MQTT_OPEN_WAIT:
		// --- INIZIO STAMPA DEBUG IN TEMPO REALE ---
	{
		static uint16_t last_len_qmt = 0;
		if (strlen((char*) mdm_rx_buf) > last_len_qmt) {
			HAL_UART_Transmit(&huart2, (uint8_t*) &mdm_rx_buf[last_len_qmt],
					strlen((char*) mdm_rx_buf) - last_len_qmt, 100);
			last_len_qmt = strlen((char*) mdm_rx_buf);
		}
		if (mdm_state != MDM_STATE_MQTT_OPEN_WAIT)
			last_len_qmt = 0;
	}
		// --- FINE STAMPA DEBUG ---

		if (strstr((char*) mdm_rx_buf, "+QMTOPEN: 0,0") != NULL
				|| strstr((char*) mdm_rx_buf, "+QMTOPEN: 0,2") != NULL) {
			LOG_MDM("[MDM] Socket MQTT Aperto. Autenticazione Broker...\r\n");
			mdm_state = MDM_STATE_MQTT_CONN;
		} else if (strstr((char*) mdm_rx_buf, "ERROR") != NULL
				|| strstr((char*) mdm_rx_buf, "+QMTOPEN: 0,-1") != NULL) {
			LOG_MDM("[MDM] Errore Socket MQTT. Riprovo al prossimo giro.\r\n");
			mdm_state = MDM_STATE_SHUTDOWN;
		}
		if (HAL_GetTick() - mdm_timer > 15000)
			mdm_state = MDM_STATE_SHUTDOWN;
		break;

	case MDM_STATE_MQTT_CONN:
		// Se la password esiste (ed è diversa da asterisco vuoto), la inviamo.
		// Altrimenti chiudiamo la stringa al Token (Username) senza inviare le virgolette vuote!
		if (strlen(sys_cfg.mqtt_pass) > 2
				&& strcmp(sys_cfg.mqtt_pass, "*") != 0) {
			sprintf(cmd_buf, "AT+QMTCONN=0,\"%s\",\"%s\",\"%s\"\r",
					sys_cfg.mqtt_client_id, sys_cfg.mqtt_user,
					sys_cfg.mqtt_pass);
		} else {
			sprintf(cmd_buf, "AT+QMTCONN=0,\"%s\",\"%s\"\r",
					sys_cfg.mqtt_client_id, sys_cfg.mqtt_user);
		}
		Svuota_Buffer_Modem();
		Invia_Comando_Modem(cmd_buf);
		mdm_timer = HAL_GetTick();
		mdm_state = MDM_STATE_MQTT_CONN_WAIT;
		break;

	case MDM_STATE_MQTT_CONN_WAIT:
		// Aspettiamo la stringa intera con i numeri finali
		if (strstr((char*) mdm_rx_buf, "+QMTCONN: 0,0,0") != NULL
				|| strstr((char*) mdm_rx_buf, "+QMTCONN: 0,0") != NULL) {
			LOG_MDM(
					"\r\n[MDM] MQTT Connesso con Successo! Inizio invio storico...\r\n");
			mqtt_pub_idx = 0;
			mdm_state = MDM_STATE_MQTT_PUB_SETUP;

		} else if (strstr((char*) mdm_rx_buf, "+QMTCONN: 0,1") != NULL
				|| strstr((char*) mdm_rx_buf, "+QMTCONN: 0,2") != NULL
				|| strstr((char*) mdm_rx_buf, "+QMTCONN: 0,3") != NULL
				|| strstr((char*) mdm_rx_buf, "+QMTCONN: 0,4") != NULL
				|| strstr((char*) mdm_rx_buf, "+QMTCONN: 0,5") != NULL) {

			// Ora entra qui SOLO se arriva un vero codice di errore completo
			char err_msg[128];
			// Usiamo %.50s per limitare la stringa a 50 caratteri massimi
			sprintf(err_msg,
					"\r\n[MDM] RIFIUTO DA UBIDOTS! Il modem dice: %.50s\r\n",
					(char*) mdm_rx_buf);
			LOG_MDM(err_msg);
			mdm_state = MDM_STATE_MQTT_DISC;

		} else if (strstr((char*) mdm_rx_buf, "ERROR\r\n") != NULL) {
			LOG_MDM("\r\n[MDM] Errore generico Modem.\r\n");
			mdm_state = MDM_STATE_MQTT_DISC;
		}

		// Se nel buffer c'è solo "+QMTCONN:" a metà, il codice ignora gli IF e aspetta il giro successivo!

		if (HAL_GetTick() - mdm_timer > 15000)
			mdm_state = MDM_STATE_MQTT_DISC;
		break;

	case MDM_STATE_MQTT_PUB_SETUP:
		HAL_IWDG_Refresh(&hiwdg);
		if (mqtt_pub_idx < pending_records_count) {

			// ORA IL TOPIC LO SCEGLI TU LIBERAMENTE DALLA PAGINA WEB!
			sprintf(cmd_buf, "AT+QMTPUB=0,0,0,%d,\"%s\"\r", sys_cfg.mqtt_retain, sys_cfg.mqtt_topic);

			Svuota_Buffer_Modem();
			Invia_Comando_Modem(cmd_buf);
			mdm_timer = HAL_GetTick();
			mdm_state = MDM_STATE_MQTT_PUB_SETUP_WAIT;
		} else {
			LOG_MDM("[MDM] Blocco MQTT inviato con successo.\r\n");

			if (pending_records_count > 0) {
				// Spostiamo avanti il cursore della Flash
				uint32_t new_read_ptr =
						pending_records_addr[pending_records_count - 1]
								+ sizeof(LogRecord);
				if (new_read_ptr >= W25Q_MAX_ADDRESS)
					new_read_ptr = W25Q_LOG_START_ADDR;
				FRAM_Write32(0x10, new_read_ptr);
			}

			uint32_t r_ptr = FRAM_Read32(0x10);
			uint32_t w_ptr = FRAM_Read32(0x00);

			if (r_ptr != w_ptr) {
				LOG_MDM(
						"[MDM] Dati ancora in coda! Carico il prossimo blocco...\r\n");
				W25Q_PrendiBus();
				pending_records_count = 0;
				uint32_t read_ptr = r_ptr;

				while (read_ptr != w_ptr && pending_records_count < max_records_per_payload) {
					LogRecord rec;
					W25Q_ReadData(read_ptr, (uint8_t*) &rec, sizeof(LogRecord));

					if (rec.timestamp != 0xFFFFFFFF
							&& rec.timestamp >= 1704067200) {
						pending_records_addr[pending_records_count] = read_ptr;
						pending_records_count++;
					}
					read_ptr += sizeof(LogRecord);
					if (read_ptr >= W25Q_MAX_ADDRESS)
						read_ptr = W25Q_LOG_START_ADDR;
				}
				W25Q_RilasciaBus();

				if (pending_records_count == 0) {
					LOG_MDM(
							"[MDM] Coda ignorata (dati sporchi). Chiudo MQTT...\r\n");
					FRAM_Write32(0x10, read_ptr); // Allinea il puntatore saltando la spazzatura
					mdm_state = MDM_STATE_MQTT_DISC;
				} else {
					mqtt_pub_idx = 0;
				}

			} else {
				LOG_MDM("[MDM] Coda svuotata. Chiudo MQTT...\r\n");
				mdm_state = MDM_STATE_MQTT_DISC;
			}
		}
		break;
	case MDM_STATE_MQTT_PUB_SETUP_WAIT:
		break;

	case MDM_STATE_MQTT_PUB_DATA: {
		mdm_bloccato_errore_fatale = 1;
		LogRecord rec;

		W25Q_PrendiBus();
		W25Q_ReadData(pending_records_addr[mqtt_pub_idx], (uint8_t*) &rec,
				sizeof(LogRecord));
		W25Q_RilasciaBus();

		// --- INIZIO CREAZIONE JSON MQTT "STILE UBIDOTS" ---
		static char json_payload[4096]; // STATIC: Salva la vita allo Stack!
		strcpy(json_payload, "{");
		int primo = 1;

		for (int i = 0; i < 4; i++) {
			if (sys_cfg.canali_A[i].enabled) {
				sprintf(cmd_buf,
						"%s\"A%d\":{\"value\":%.3f,\"timestamp\":%lu000}",
						primo ? "" : ",", i + 1, rec.analogici[i],
						rec.timestamp);
				strcat(json_payload, cmd_buf);
				primo = 0;
			}
		}
		for (int i = 0; i < 6; i++) {
			if (sys_cfg.canali_D[i].modo > 0) {
				if (sys_cfg.canali_D[i].modo == 1) { // CONTATORE
					float peso =
							sys_cfg.canali_D[i].peso_impulso != 0 ?
									sys_cfg.canali_D[i].peso_impulso : 1.0f;
					float molt =
							sys_cfg.canali_D[i].molt_tot != 0 ?
									sys_cfg.canali_D[i].molt_tot : 1.0f;
					float tot_p = (float) rec.totalizzatore[i] * peso * molt;
					float tot_n = (float) rec.totalizzatore_neg[i] * peso
							* molt;
					float port_netta = rec.portata[i] - rec.portata_neg[i];

					sprintf(cmd_buf,
							"%s\"D%d_tot_P\":{\"value\":%.3f,\"timestamp\":%lu000},\"D%d_tot_N\":{\"value\":%.3f,\"timestamp\":%lu000},\"D%d_portata\":{\"value\":%.3f,\"timestamp\":%lu000}",
							primo ? "" : ",", i + 1, tot_p, rec.timestamp,
							i + 1, tot_n, rec.timestamp, i + 1, port_netta,
							rec.timestamp);
					strcat(json_payload, cmd_buf);
					primo = 0;
				} else if (sys_cfg.canali_D[i].modo == 2) { // STATO I/O
					sprintf(cmd_buf,
							"%s\"D%d_st\":{\"value\":%d,\"timestamp\":%lu000}",
							primo ? "" : ",", i + 1,
							(rec.digital_state & (1 << i)) ? 1 : 0,
							rec.timestamp);
					strcat(json_payload, cmd_buf);
					primo = 0;
				}
			}
		}
		for (int i = 0; i < 8; i++) {
			if (sys_cfg.canali_M[i].enabled) {
				sprintf(cmd_buf,
						"%s\"M%d\":{\"value\":%.3f,\"timestamp\":%lu000}",
						primo ? "" : ",", i + 1, rec.modbus[i], rec.timestamp);
				strcat(json_payload, cmd_buf);
				primo = 0;
			}
		}
		if (sys_cfg.math_en == 1 || sys_cfg.av_en == 1 || sys_cfg.av_en == 2) {
		    sprintf(cmd_buf,
					"%s\"math_tot\":{\"value\":%.3f,\"timestamp\":%lu000},\"math_prt\":{\"value\":%.3f,\"timestamp\":%lu000}",
					primo ? "" : ",", rec.math_tot, rec.timestamp,
					rec.math_portata, rec.timestamp);
			strcat(json_payload, cmd_buf);
			primo = 0;
		}

		// ---> AGGIUNTA BATTERIE SU MQTT <---
				if (!primo) strcat(json_payload, ",");
				sprintf(cmd_buf, "\"vbat_main\":{\"value\":%.3f,\"timestamp\":%lu000},\"vbat_int\":{\"value\":%.3f,\"timestamp\":%lu000}",
					rec.vbat_main, rec.timestamp, rec.vbat_int, rec.timestamp);
				strcat(json_payload, cmd_buf);
				primo = 0;
				// ----------------------------------------------


		// --- INVIO CONFIGURAZIONE E DIAGNOSTICA VIA MQTT ---
		if (mqtt_pub_idx == (pending_records_count - 1)
				&& flag_invia_report == 1) {
			flag_invia_report = 0;
			static char config_str[4000]; // STATIC: Niente piu' Stack Overflow!
			memset(config_str, 0, sizeof(config_str)); // Pulisce le scorie
			Genera_Stringa_Configurazione(config_str);
			if (!primo)
				strcat(json_payload, ",");
			strcat(json_payload, config_str);
		}

		strcat(json_payload, "}");
		// --- FINE CREAZIONE JSON MQTT ---

		// Terminatore MQTT obbligatorio (CTRL+Z)
		int len = strlen(json_payload);
		json_payload[len] = 0x1A;
		json_payload[len + 1] = '\0';

		// --- INIZIO MODIFICA DEBUG ---
		char debug_msg[64];
		sprintf(debug_msg, "\r\n[MDM] Payload JSON (%d byte):\r\n", len);
		HAL_UART_Transmit(&huart2, (uint8_t*) debug_msg, strlen(debug_msg),
				100);
		HAL_UART_Transmit(&huart3, (uint8_t*) debug_msg, strlen(debug_msg),
				100);

		// Timeout alzato a 2000 per gestire JSON lunghi senza blocchi
		HAL_UART_Transmit(&huart2, (uint8_t*) json_payload, len, 2000);
		HAL_UART_Transmit(&huart3, (uint8_t*) json_payload, len, 2000);

		HAL_UART_Transmit(&huart2, (uint8_t*) "\r\n", 2, 100);
		HAL_UART_Transmit(&huart3, (uint8_t*) "\r\n", 2, 100);
		// --- FINE MODIFICA DEBUG ---

		json_payload[len] = 0x1A;
		json_payload[len + 1] = '\0';

		// ---> FINE MODIFICA: SEMAFORO VERDE (Via libera al background) <---
		        mdm_bloccato_errore_fatale = 0;

		Svuota_Buffer_Modem();
		HAL_UART_Transmit(&huart4, (uint8_t*) json_payload, len + 1, 1000);

		mdm_timer = HAL_GetTick();
		mdm_state = MDM_STATE_MQTT_PUB_DATA_WAIT;
	}
		break;

	case MDM_STATE_MQTT_PUB_DATA_WAIT:
		if (strstr((char*) mdm_rx_buf, "+QMTPUB: 0,0,0") != NULL) {
			char msg[64];
			sprintf(msg, "\r\n[MDM] -> Pacchetto %d di %d INVIATO.\r\n",
					mqtt_pub_idx + 1, pending_records_count);
			LOG_MDM(msg);
			mqtt_pub_idx++;
			mdm_state = MDM_STATE_MQTT_PUB_SETUP;
		} else if (strstr((char*) mdm_rx_buf, "ERROR") != NULL) {
			LOG_MDM(
					"\r\n[MDM] Errore invio pacchetto MQTT. Aborto flusso.\r\n");
			mdm_state = MDM_STATE_MQTT_DISC;
		}
		if (HAL_GetTick() - mdm_timer > 15000)
			mdm_state = MDM_STATE_MQTT_DISC;
		break;

	case MDM_STATE_MQTT_DISC:
			LOG_MDM("\r\n[MDM] Chiusura sicura connessione MQTT.\r\n");
			Svuota_Buffer_Modem();
			Invia_Comando_Modem("AT+QMTDISC=0\r");
			mdm_timer = HAL_GetTick();

			// --- NOVITA': PASSA IL TESTIMONE AL SECONDO SERVER DOPO MQTT ---
			if (sys_cfg.server2_en == 1) {
				uint32_t w = FRAM_Read32(0x00);
				uint32_t r2 = FRAM_Read32(0x14);
				if (r2 < W25Q_LOG_START_ADDR || r2 > W25Q_MAX_ADDRESS) { r2 = w; FRAM_Write32(0x14, r2); }
				if (r2 != w) {
					target_server = 2;
					LOG_MDM("\r\n[MDM] Inizio ciclo HTTP per SECONDO SERVER...\r\n");
					mdm_state = MDM_STATE_HTTP_CONFIG_2;
					break;
				}
			}

			mdm_state = MDM_STATE_SHUTDOWN;
			break;
		// ==============================================================

	case MDM_STATE_SHUTDOWN: {
			LOG_MDM("[MDM] Spegnimento morbido (Deregistrazione rete)...\r\n");
			Svuota_Buffer_Modem();
			Invia_Comando_Modem("AT+QPOWD=1\r");

			// Diamo al Quectel fino a 5 secondi per sganciarsi elegantemente dall'antenna TIM/Vodafone
			Attendi_Risposta_Modem("POWER DOWN", NULL, 5000);

			LOG_MDM("[MDM] Taglio alimentazione fisica...\r\n");
			HAL_GPIO_WritePin(GPIOE, PE1_MODEM_PWR_Pin, GPIO_PIN_RESET);

			mdm_bloccato_errore_fatale = 0; // <--- SICUREZZA TOTALE A FINE INVIO
			s2_invia_report = 0;            // <--- QUI (azzeramento a fine ciclo)
						mdm_task_active = 0;
						richiesta_csq = 0;
						richiesta_invio_sms = 0;
						mdm_state = MDM_STATE_POWER_OFF;
			if (richiesta_invio_dati != 1)
				richiesta_invio_dati = 0;
			char msg[64];
			sprintf(msg, "[SYS] Modem OFF. Prossimo invio (Epoch: %lu)\r\n", prossimo_invio_epoch);
			LOG_MDM(msg);
		}
			break;

	default:
		break;
	}
 }

uint32_t Calcola_CRC32(uint8_t *dati, uint16_t lunghezza) {
	uint32_t crc = 0xFFFFFFFF;
	for (uint16_t i = 0; i < lunghezza; i++) {
		crc ^= dati[i];
		for (uint8_t j = 0; j < 8; j++) {
			if (crc & 1)
				crc = (crc >> 1) ^ 0xEDB88320;
			else
				crc >>= 1;
		}
	}
	return ~crc;
}

uint16_t Calcola_CRC16_Modbus(uint8_t *buf, uint16_t len) {
	uint16_t crc = 0xFFFF;
	for (uint16_t pos = 0; pos < len; pos++) {
		crc ^= (uint16_t) buf[pos];
		for (int i = 8; i != 0; i--) {
			if ((crc & 0x0001) != 0) {
				crc >>= 1;
				crc ^= 0xA001;
			} else
				crc >>= 1;
		}
	}
	return crc;
}


// =========================================================================
// MOTORE MODBUS MASTER ASINCRONO (V2.9) - CON RETRY E SUPPORTO FLOAT64 E NIVUS KDO!
// =========================================================================
void Gestione_Modbus_Master_Task(void) {
	// ---> RIARMO VARIABILI DURANTE IL LETARGO <---
	static uint8_t mb_pronto_stampato = 0;
	static uint8_t polling_avviato = 0;
	static uint32_t tick_accensione_rs485 = 0;

	if (fase_warmup == 0) {
		mb_pronto_stampato = 0;
		polling_avviato = 0;
	}

	uint8_t on = (esp_abilitato || sys_cfg.modo_lavoro > 0 || fase_warmup);
	if (!on) return;

	// 1. SERRATURA HARDWARE: Se il Pin non ha corrente, mi blocco in silenzio!
	if (HAL_GPIO_ReadPin(GPIOE, PE2_RS485_PWR_Pin) == GPIO_PIN_RESET) return;

	// 2. REGISTRAZIONE ACCENSIONE (Inizio del Boot dei sensori)
	if (fase_warmup == 1 && mb_pronto_stampato == 0) {
		mb_pronto_stampato = 1;
		tick_accensione_rs485 = HAL_GetTick(); // Memorizza l'istante esatto del Click del relè
		char dbg_mb[128];
		sprintf(dbg_mb, "\r\n[SYS] RS485 ACCESA FISICAMENTE! Silenzio radio per boot sensori...\r\n");
		HAL_UART_Transmit(&huart2, (uint8_t*) dbg_mb, strlen(dbg_mb), 100);
		if (sys_cfg.trace_mode == 1) HAL_UART_Transmit(&huart3, (uint8_t*) dbg_mb, strlen(dbg_mb), 100);
	}

	// 3. SILENZIO STAMPA DINAMICO (5s base + 1s ogni 4 nodi attivi)
		if (fase_warmup == 1) {
			uint8_t nodi_attivi = 0;
			for (int n = 0; n < 32; n++) {
				if (sys_cfg.canali_M[n].enabled) nodi_attivi++;
			}
			uint32_t sec_polling = 5 + (nodi_attivi / 4); // Es: 2 nodi = 5s, 16 nodi = 9s, 32 nodi = 13s

			uint32_t attesa_boot_ms = 0;
			if (sys_cfg.mb_warmup_sec > sec_polling) {
				attesa_boot_ms = (sys_cfg.mb_warmup_sec - sec_polling) * 1000;
			}

			if ((HAL_GetTick() - tick_accensione_rs485) < attesa_boot_ms) {
				return; // Lascia avviare i sensori in pace
			}

			if (polling_avviato == 0) {
				polling_avviato = 1;
				HAL_UART_Transmit(&huart2, (uint8_t*) "\r\n[SYS] Sensori RS485 stabilizzati! INIZIO POLLING...\r\n", 55, 100);
			}
		}

		static uint8_t tx_buf_mb[16];
		static uint32_t t_silenzio_linea = 0;
		static uint8_t err_count_mb[32] = {0};

		if (mb_master_state == MB_IDLE && (HAL_GetTick() - t_silenzio_linea) < 20) return;

	switch (mb_master_state) {

		case MB_IDLE: {
			static uint32_t ultimo_invio_nodo[32] = {0};

			for (int i = 0; i < 32; i++) {
				mb_current_node++;
				if (mb_current_node >= 32) mb_current_node = 0;

				if (sys_cfg.canali_M[mb_current_node].enabled) {
					if ((HAL_GetTick() - ultimo_invio_nodo[mb_current_node]) >= 1000) {
						ultimo_invio_nodo[mb_current_node] = HAL_GetTick();

						uint8_t id = sys_cfg.canali_M[mb_current_node].slave_id;
						uint8_t fc = sys_cfg.canali_M[mb_current_node].funzione;
						uint16_t reg = sys_cfg.canali_M[mb_current_node].registro;

						// ===============================================
						// MODALITÀ NIVUS KDO (FC = 20)
						// ===============================================
						if (fc == 20) {
							tx_buf_mb[0] = 0x68; // Start Byte
							tx_buf_mb[1] = 0x03; // LE
							tx_buf_mb[2] = 0x03; // LEr
							tx_buf_mb[3] = 0x68; // Start Byte
							tx_buf_mb[4] = 0x60; // DA (Nivus = 96)
							tx_buf_mb[5] = 0x01; // SA (Master = 1)
							tx_buf_mb[6] = 0x14; // FC (20 in HEX)
							tx_buf_mb[7] = 0x75; // Checksum calcolato fisso
							tx_buf_mb[8] = 0x16; // Stop Mark

							mb_expected_bytes = 22; // La risposta del KDO è lunga fissa 22 bytes
							mb_rx_idx = 0;

							HAL_UART_AbortReceive(&huart1);
							volatile uint32_t tmpreg = huart1.Instance->SR;
							tmpreg = huart1.Instance->DR;
							(void) tmpreg;
							__HAL_UART_CLEAR_OREFLAG(&huart1);

							HAL_GPIO_WritePin(GPIOE, PE9_RS485_DIR_Pin, GPIO_PIN_SET);
							for(volatile int x=0; x<500; x++);

							mb_master_state = MB_TX;
							mb_timer_start = HAL_GetTick();

							HAL_UART_Transmit_IT(&huart1, tx_buf_mb, 9); // Invia i 9 byte KDO
							return;
						}
						// ===============================================
						// MODALITÀ MODBUS STANDARD
						// ===============================================
						else {
							// CALCOLO NUMERO REGISTRI IN BASE AL TIPO
							uint16_t words = 1; // Default INT16
							if (sys_cfg.canali_M[mb_current_node].tipo_dato == 1) words = 2; // Float32
							else if (sys_cfg.canali_M[mb_current_node].tipo_dato == 2) words = 4; // Float64 (Double)

							tx_buf_mb[0] = id;
							tx_buf_mb[1] = fc;
							tx_buf_mb[2] = (reg >> 8) & 0xFF;
							tx_buf_mb[3] = reg & 0xFF;
							tx_buf_mb[4] = (words >> 8) & 0xFF;
							tx_buf_mb[5] = words & 0xFF;

							uint16_t crc = Calcola_CRC16_Modbus(tx_buf_mb, 6);
							tx_buf_mb[6] = crc & 0xFF;
							tx_buf_mb[7] = (crc >> 8) & 0xFF;

							mb_expected_bytes = 3 + (words * 2) + 2;
							mb_rx_idx = 0;

							HAL_UART_AbortReceive(&huart1);
							volatile uint32_t tmpreg = huart1.Instance->SR;
							tmpreg = huart1.Instance->DR;
							(void) tmpreg;
							__HAL_UART_CLEAR_OREFLAG(&huart1);

							HAL_GPIO_WritePin(GPIOE, PE9_RS485_DIR_Pin, GPIO_PIN_SET);
							for(volatile int x=0; x<500; x++);

							mb_master_state = MB_TX;
							mb_timer_start = HAL_GetTick();

							HAL_UART_Transmit_IT(&huart1, tx_buf_mb, 8);
							return;
						}
					}
				}
			}
			break;
		}

		case MB_TX:
			if ((HAL_GetTick() - mb_timer_start) > 100) {
				HAL_GPIO_WritePin(GPIOE, PE9_RS485_DIR_Pin, GPIO_PIN_RESET);
				HAL_UART_AbortTransmit(&huart1);
				mb_master_state = MB_ERROR;
			}
			break;

		case MB_WAIT_RX: {
			uint32_t tout = sys_cfg.mb_timeout_ms;
			if (tout == 0 || tout > 3000) tout = 3000;

			if ((HAL_GetTick() - mb_timer_start) > tout) {
				mb_master_state = MB_ERROR;
			}
			break;
		}

		case MB_DONE: {
			uint8_t fc_atteso = sys_cfg.canali_M[mb_current_node].funzione;

			// ===============================================
			// PARSING PROTOCOLLO NIVUS KDO (FC = 20)
			// ===============================================
			if (fc_atteso == 20) {
				// Controlla che i byte cardine siano al loro posto
				if (mb_rx_idx == 22 && mb_rx_buf[0] == 0x68 && mb_rx_buf[21] == 0x16) {

					// Controllo Checksum Nivus proprietario
					uint8_t calc_cs = 0;
					for (int k = 4; k <= 19; k++) {
						calc_cs += mb_rx_buf[k];
					}

					if (calc_cs == mb_rx_buf[20]) {
											float valore_letto = 0.0f;
											uint16_t reg = sys_cfg.canali_M[mb_current_node].registro;

											if (reg == 0) {
												// Velocità in mm/s -> lo trasformiamo in m/s tramite il moltiplicatore Web
												int16_t vel = (mb_rx_buf[7] << 8) | mb_rx_buf[8];
												valore_letto = (float)vel;
											} else if (reg == 1) {
												// Livello in mm -> in metri
												uint16_t liv = (mb_rx_buf[14] << 8) | mb_rx_buf[15];
												valore_letto = (float)liv;
											} else if (reg == 2) {
												// Temperatura in 0.1 °C -> in °C
												int16_t temp = (mb_rx_buf[12] << 8) | mb_rx_buf[13];
												valore_letto = (float)temp;
											} else if (reg == 3) {
												// Qualità del Segnale in % (Byte 9)
												uint8_t qual = mb_rx_buf[9];
												valore_letto = (float)qual;
											}

											current_log.modbus[mb_current_node] = (valore_letto * sys_cfg.canali_M[mb_current_node].moltiplicatore) + sys_cfg.canali_M[mb_current_node].offset;
											err_count_mb[mb_current_node] = 0; // SUCCESSO!

											t_silenzio_linea = HAL_GetTick();
											mb_master_state = MB_IDLE;
											break;
										}
				}
			}
			// ===============================================
			// PARSING MODBUS RTU STANDARD
			// ===============================================
			else if (mb_rx_idx >= 5 && mb_rx_idx == mb_expected_bytes) {
				uint16_t rx_crc = mb_rx_buf[mb_rx_idx - 2] | (mb_rx_buf[mb_rx_idx - 1] << 8);
				uint16_t calc_crc = Calcola_CRC16_Modbus((uint8_t*)mb_rx_buf, mb_rx_idx - 2);

				if (rx_crc == calc_crc && mb_rx_buf[1] == fc_atteso) {

					uint8_t td = sys_cfg.canali_M[mb_current_node].tipo_dato;
					uint8_t fmt = sys_cfg.canali_M[mb_current_node].plc_format;
					float valore_letto = 0.0f;

					if (td == 0) { // INT16 (1 Registro)
						int16_t raw_int = (mb_rx_buf[3] << 8) | mb_rx_buf[4];
						valore_letto = (float) raw_int;

					} else if (td == 1) { // FLOAT 32 (2 Registri)
						uint32_t raw_float = 0;
						if (fmt == 0) raw_float = ((uint32_t)mb_rx_buf[3] << 24) | ((uint32_t)mb_rx_buf[4] << 16) | ((uint32_t)mb_rx_buf[5] << 8) | mb_rx_buf[6];
						else if (fmt == 1) raw_float = ((uint32_t)mb_rx_buf[5] << 24) | ((uint32_t)mb_rx_buf[6] << 16) | ((uint32_t)mb_rx_buf[3] << 8) | mb_rx_buf[4];
						else if (fmt == 2) raw_float = ((uint32_t)mb_rx_buf[4] << 24) | ((uint32_t)mb_rx_buf[3] << 16) | ((uint32_t)mb_rx_buf[6] << 8) | mb_rx_buf[5];
						else if (fmt == 3) raw_float = ((uint32_t)mb_rx_buf[6] << 24) | ((uint32_t)mb_rx_buf[5] << 16) | ((uint32_t)mb_rx_buf[4] << 8) | mb_rx_buf[3];
						memcpy(&valore_letto, &raw_float, sizeof(float));

					} else if (td == 2) { // FLOAT 64 (Double - 4 Registri)
						uint64_t raw_double = 0;
						if (fmt == 0) { // ABCDEFGH (Standard Big-Endian)
							raw_double = ((uint64_t)mb_rx_buf[3] << 56) | ((uint64_t)mb_rx_buf[4] << 48) | ((uint64_t)mb_rx_buf[5] << 40) | ((uint64_t)mb_rx_buf[6] << 32) |
										 ((uint64_t)mb_rx_buf[7] << 24) | ((uint64_t)mb_rx_buf[8] << 16) | ((uint64_t)mb_rx_buf[9] << 8)  | (uint64_t)mb_rx_buf[10];
						} else if (fmt == 1) { // GHEFCDAB (Word Swap)
							raw_double = ((uint64_t)mb_rx_buf[9] << 56) | ((uint64_t)mb_rx_buf[10] << 48)| ((uint64_t)mb_rx_buf[7] << 40) | ((uint64_t)mb_rx_buf[8] << 32) |
										 ((uint64_t)mb_rx_buf[5] << 24) | ((uint64_t)mb_rx_buf[6] << 16) | ((uint64_t)mb_rx_buf[3] << 8)  | (uint64_t)mb_rx_buf[4];
						} else if (fmt == 2) { // BADCFEHG (Byte Swap)
							raw_double = ((uint64_t)mb_rx_buf[4] << 56) | ((uint64_t)mb_rx_buf[3] << 48) | ((uint64_t)mb_rx_buf[6] << 40) | ((uint64_t)mb_rx_buf[5] << 32) |
										 ((uint64_t)mb_rx_buf[8] << 24) | ((uint64_t)mb_rx_buf[7] << 16) | ((uint64_t)mb_rx_buf[10] << 8) | (uint64_t)mb_rx_buf[9];
						} else if (fmt == 3) { // HGFEDCBA (Little Endian)
							raw_double = ((uint64_t)mb_rx_buf[10] << 56)| ((uint64_t)mb_rx_buf[9] << 48) | ((uint64_t)mb_rx_buf[8] << 40) | ((uint64_t)mb_rx_buf[7] << 32) |
										 ((uint64_t)mb_rx_buf[6] << 24) | ((uint64_t)mb_rx_buf[5] << 16) | ((uint64_t)mb_rx_buf[4] << 8)  | (uint64_t)mb_rx_buf[3];
						}

						// Traduzione sicura da 64 a 32 bit per il log!
						double val_d = 0.0;
						memcpy(&val_d, &raw_double, sizeof(double));
						valore_letto = (float)val_d;
					}

					current_log.modbus[mb_current_node] = (valore_letto * sys_cfg.canali_M[mb_current_node].moltiplicatore) + sys_cfg.canali_M[mb_current_node].offset;
					err_count_mb[mb_current_node] = 0; // SUCCESSO!

					t_silenzio_linea = HAL_GetTick();
					mb_master_state = MB_IDLE;
					break;
				}
			}

			mb_master_state = MB_ERROR;
			break;
		}

		case MB_ERROR:
			HAL_UART_AbortReceive(&huart1);
			err_count_mb[mb_current_node]++;

			// Scrive -9999.0 SOLO dopo 3 Timeout di fila
			if (err_count_mb[mb_current_node] >= 3) {
				current_log.modbus[mb_current_node] = -9999.0f;
				err_count_mb[mb_current_node] = 3;
			}

			t_silenzio_linea = HAL_GetTick();
			mb_master_state = MB_IDLE;
			break;
	}
}

uint32_t rtc_to_epoch(uint8_t year, uint8_t month, uint8_t day, uint8_t hour,
		uint8_t min, uint8_t sec) {
	uint32_t days = 0;
	uint16_t y = year + 2000;
	// Calcolo anni bisestili dal 1970
	for (uint16_t i = 1970; i < y; i++) {
		if ((i % 4 == 0 && i % 100 != 0) || (i % 400 == 0))
			days += 366;
		else
			days += 365;
	}
	// Giorni per ogni mese
	static const uint8_t days_in_month[] = { 31, 28, 31, 30, 31, 30, 31, 31, 30,
			31, 30, 31 };
	for (uint8_t i = 1; i < month; i++) {
		days += days_in_month[i - 1];
		if (i == 2 && ((y % 4 == 0 && y % 100 != 0) || (y % 400 == 0)))
			days++;
	}
	days += day - 1;
	return (days * 86400) + (hour * 3600) + (min * 60) + sec;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
	// 1. GESTIONE ESP32 (USART3)
	if (huart->Instance == USART3) {
		debug_esp_rx_count++;
		if (rx_byte_esp == 0xFF || rx_byte_esp > 127) {
			HAL_UART_Receive_IT(&huart3, (uint8_t*) &rx_byte_esp, 1);
			return;
		}

		// ELIMINATA: Non permettiamo più al rumore seriale di tenere sveglia la CPU all'infinito!
		// timer_spegnimento_esp = HAL_GetTick();

		if (rx_byte_esp == '\n' || rx_byte_esp == '\r') {
			if (rx_idx_esp > 0) {
				rx_buffer_esp[rx_idx_esp] = '\0';
				cmd_ready = 1;
			}
		} else if (rx_idx_esp < 255 && cmd_ready == 0) {
			rx_buffer_esp[rx_idx_esp++] = rx_byte_esp;
		}
		HAL_UART_Receive_IT(&huart3, (uint8_t*) &rx_byte_esp, 1);
	}
	// 2. GESTIONE DEBUG (USART2)
	else if (huart->Instance == USART2) {
		if (rx_byte_debug == '\n' || rx_byte_debug == '\r') {
			if (rx_idx_debug > 0) {
				rx_buffer_debug[rx_idx_debug] = '\0';
				cmd_ready_debug = 1;
			}
		} else if (rx_idx_debug < 255 && cmd_ready_debug == 0) {
			rx_buffer_debug[rx_idx_debug++] = rx_byte_debug;
		}
		HAL_UART_Receive_IT(&huart2, (uint8_t*) &rx_byte_debug, 1);
	}
	// 3. GESTIONE MODEM (UART4)
	else if (huart->Instance == UART4) {
		if (mdm_rx_idx < 1022) {
			mdm_rx_buf[mdm_rx_idx++] = rx_byte_modem;
			mdm_rx_buf[mdm_rx_idx] = '\0'; // Terminatore sempre garantito
		} else {
			// Sicurezza anti-overflow estrema
			mdm_rx_idx = 0;
			mdm_rx_buf[0] = '\0';
		}
		HAL_UART_Receive_IT(&huart4, (uint8_t*) &rx_byte_modem, 1);
	}

	// 4. GESTIONE MODBUS SLAVE (USART6)
			else if (huart->Instance == USART6) { // <--- USART 6
				if (mbs_rx_idx < 255) {
					mbs_rx_buf[mbs_rx_idx++] = rx_byte_mbs;
					mbs_last_rx_time = HAL_GetTick();
				}
				HAL_UART_Receive_IT(&huart6, (uint8_t*) &rx_byte_mbs, 1); // <--- huart6
			}
	// 5. GESTIONE MODBUS MASTER ASINCRONO E NIVUS (USART1)
				else if (huart->Instance == USART1) {
					if (mb_master_state == MB_WAIT_RX) {

						// Selezioniamo il primo byte che ci aspettiamo di ricevere!
						uint8_t expected_first_byte = sys_cfg.canali_M[mb_current_node].slave_id;
						if (sys_cfg.canali_M[mb_current_node].funzione == 20) {
							expected_first_byte = 0x68; // Start byte del Nivus KDO
						}

						if (mb_rx_idx == 0) {
							// Ignora i glitch fantasma, cattura solo l'ID Modbus o lo Start Byte KDO
							if (rx_byte_modbus == expected_first_byte) {
								mb_rx_buf[mb_rx_idx++] = rx_byte_modbus;
							}
						} else {
							mb_rx_buf[mb_rx_idx++] = rx_byte_modbus;

							// Applica il trucco dell'Eccezione Modbus SOLO se non siamo in modalità KDO
							if (sys_cfg.canali_M[mb_current_node].funzione != 20) {
								if (mb_rx_idx == 2 && (mb_rx_buf[1] & 0x80)) {
									mb_expected_bytes = 5;
								}
							}

							// Pacchetto completo!
							if (mb_rx_idx >= mb_expected_bytes) {
								mb_master_state = MB_DONE;
							}
						}
					}
					// Riattiva l'ascolto per il prossimo byte
					HAL_UART_Receive_IT(&huart1, (uint8_t*) &rx_byte_modbus, 1);
				}
	}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
	// --- IL DEFIBRILLATORE SERIALE V4 (CON QUARANTENA) ---

	if (huart->Instance == UART4) {
			HAL_UART_AbortReceive(huart);
			__HAL_UART_CLEAR_OREFLAG(huart);
			__HAL_UART_CLEAR_NEFLAG(huart);
			__HAL_UART_CLEAR_FEFLAG(huart);
			// NESSUNA QUARANTENA: L'hardware ha avuto un calo di tensione, riaccendiamo subito la seriale!
			HAL_UART_Receive_IT(&huart4, (uint8_t*) &rx_byte_modem, 1);

	} else if (huart->Instance == USART3) {
		debug_esp_err_count++;
		HAL_UART_AbortReceive(huart);
		__HAL_UART_CLEAR_OREFLAG(huart);
		__HAL_UART_CLEAR_NEFLAG(huart);
		__HAL_UART_CLEAR_FEFLAG(huart);
		uart3_cooldown = HAL_GetTick() + 1000; // Quarantena di 1 secondo!
	} else if (huart->Instance == USART2) {
		HAL_UART_AbortReceive(huart);
		__HAL_UART_CLEAR_OREFLAG(huart);
		__HAL_UART_CLEAR_NEFLAG(huart);
		__HAL_UART_CLEAR_FEFLAG(huart);
		uart2_cooldown = HAL_GetTick() + 1000; // Quarantena di 1 secondo!
	}

	else if (huart->Instance == USART6) { // <--- USART 6
			HAL_UART_AbortReceive(huart);
			__HAL_UART_CLEAR_OREFLAG(huart);
			__HAL_UART_CLEAR_NEFLAG(huart);
			__HAL_UART_CLEAR_FEFLAG(huart);

			// IL SEGRETO E' QUI: NON azzeriamo più mbs_rx_idx!
			// Il glitch di fine pacchetto viene scartato dal micro, ma i byte buoni restano nel buffer!

			char msg_err[] = "\r\n[ERR] Glitch RS485 a fine pacchetto. Dati salvi!\r\n";
			HAL_UART_Transmit(&huart2, (uint8_t*)msg_err, strlen(msg_err), 100);

			HAL_UART_Receive_IT(&huart6, (uint8_t*) &rx_byte_mbs, 1); // <--- huart6
		}

		// GESTIONE ERRORI MODBUS MASTER (UART1)
		else if (huart->Instance == USART1) {
				HAL_UART_AbortReceive(huart);
				__HAL_UART_CLEAR_OREFLAG(huart);
				__HAL_UART_CLEAR_NEFLAG(huart);
				__HAL_UART_CLEAR_FEFLAG(huart);
				// Manteniamo viva la ricezione asincrona nonostante l'errore hardware
				HAL_UART_Receive_IT(&huart1, (uint8_t*) &rx_byte_modbus, 1);
			}
	}

// =========================================================================
// CALLBACK DI FINE TRASMISSIONE (Spegne il chip RS485 asincrono)
// =========================================================================
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
	if (huart->Instance == USART1) {
		// La trasmissione hardware è finita: abbassiamo la direzione
		HAL_GPIO_WritePin(GPIOE, PE9_RS485_DIR_Pin, GPIO_PIN_RESET);

		// Svuotiamo l'eco
		volatile uint32_t tmpreg = huart1.Instance->SR;
		tmpreg = huart1.Instance->DR;
		(void) tmpreg;
		__HAL_UART_CLEAR_OREFLAG(&huart1);

		// Passiamo allo stato di ricezione asincrona
		mb_master_state = MB_WAIT_RX;

		// --- LA RIGA MANCANTE: ACCENDIAMO LE ORECCHIE! ---
		HAL_UART_Receive_IT(&huart1, (uint8_t*) &rx_byte_modbus, 1);
	}
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
	HAL_IWDG_Refresh(&hiwdg);
	uint32_t now = HAL_GetTick();

	// --- SCUDO ANTI-RUMORE PER IL PIN DI WAKEUP (PD8) ---
		if (GPIO_Pin == WAKEUP_Pin) {

			// FILTRO INDUSTRIALE ESTREMO: 100 campioni spalmati su ~200 millisecondi!
			uint8_t letture_valide = 0;
			for (int i = 0; i < 100; i++) {
				if (HAL_GPIO_ReadPin(GPIOD, WAKEUP_Pin) == GPIO_PIN_SET) {
					letture_valide++;
				}
				// Pausa da ~2 millisecondi
				for (volatile uint32_t d = 0; d < 4000; d++);
			}

			// Il tuo dito tiene premuto per molto più di 200ms, il rumore del TPS no.
			if (letture_valide > 90) {
				esp_abilitato = 1;
				timer_spegnimento_esp = now;
				richiesta_risveglio = 1;
			}
		}

	// Corretta mappatura hardware degli ingressi digitali (PD9 -> PD14)
	for (int i = 0; i < 6; i++) {
		uint16_t p = (i == 0) ? GPIO_PIN_9 : (i == 1) ? GPIO_PIN_10 :
						(i == 2) ? GPIO_PIN_11 : (i == 3) ? GPIO_PIN_12 :
						(i == 4) ? GPIO_PIN_13 : GPIO_PIN_14;

		if (sys_cfg.canali_D[i].modo == 1 && GPIO_Pin == p) {

			// NESSUN DEBOUNCE SOFTWARE!
			// Ci fidiamo dell'onda quadra del sensore magnetico e della coda hardware.

			// --- CUORE DEL FLUSSO NEGATIVO ---
			uint8_t dritto = 1;
			if (sys_cfg.canali_D[i].pin_dir >= 1
					&& sys_cfg.canali_D[i].pin_dir <= 6) {
				int pin_t = sys_cfg.canali_D[i].pin_dir - 1;
				uint16_t gpio_p = (pin_t == 0) ? GPIO_PIN_4 :
									(pin_t == 1) ? GPIO_PIN_5 :
									(pin_t == 2) ? GPIO_PIN_6 :
									(pin_t == 3) ? GPIO_PIN_7 :
									(pin_t == 4) ? GPIO_PIN_8 : GPIO_PIN_9;
				uint8_t stato_dir = HAL_GPIO_ReadPin(GPIOD, gpio_p);
				if (sys_cfg.canali_D[i].logica_dir == 0) {
					dritto = (stato_dir == 1) ? 1 : 0;
				} else {
					dritto = (stato_dir == 1) ? 0 : 1;
				}
			}

			if (dritto) {
				current_log.totalizzatore[i]++;
			} else {
				current_log.totalizzatore_neg[i]++;
			}
			richiesta_salvataggio_tot = 1;

			// --- INIZIO DUPLICAZIONE IMPULSO (USCITE) ---
			for (int o = 0; o < 6; o++) {
				if (sys_cfg.out_mirror[o] == (i + 1)) {
					uint16_t out_pin;
					GPIO_TypeDef *out_port;
					if (o == 0) {
						out_pin = GPIO_PIN_4;
						out_port = GPIOD;
					} else if (o == 1) {
						out_pin = GPIO_PIN_5;
						out_port = GPIOD;
					} else if (o == 2) {
						out_pin = GPIO_PIN_6;
						out_port = GPIOD;
					} else if (o == 3) {
						out_pin = GPIO_PIN_7;
						out_port = GPIOD;
					} else if (o == 4) {
						out_pin = GPIO_PIN_15;
						out_port = GPIOD;
					} else if (o == 5) {
						out_pin = GPIO_PIN_5;
						out_port = GPIOC;
					}

					HAL_GPIO_WritePin(out_port, out_pin, GPIO_PIN_SET);
					out_timer[o] = HAL_GetTick();
					out_state[o] = 1;
				}
			}
			last_irq_time[i] = now;
		}
	}
}

void elabora_comando_esp(char *cmd) {
	HAL_IWDG_Refresh(&hiwdg);

	// --- INIZIO MODALITÀ PAPPAGALLO ---
	if (strncmp(cmd, "[DEBUG]", 7) == 0) {
		timer_spegnimento_esp = HAL_GetTick(); // Rinnovo vita valido
		HAL_UART_Transmit(&huart2, (uint8_t*) cmd, strlen(cmd), 100);
		HAL_UART_Transmit(&huart2, (uint8_t*) "\r\n", 2, 100);
		return; // Esce senza cercare "CMD:"
	}
	// --- FINE MODALITÀ PAPPAGALLO ---

	char *clean = strstr(cmd, "CMD:");
	if (clean == NULL) return; // Se e' spazzatura, esce SUBITO ignorandola!

	// --- RINNOVO VITA ESP32 ---
	// Se il comando è VERO, azzeriamo il cronometro!
	timer_spegnimento_esp = HAL_GetTick();

	HAL_UART_Transmit(&huart2, (uint8_t*) "DEBUG_RX: ", 10, 100);
	HAL_UART_Transmit(&huart2, (uint8_t*) clean, strlen(clean), 100);

	if (strncmp(cmd, "CMD:COM,", 8) == 0) {
	        strtok(cmd, ",");
	        char *apn = strtok(NULL, ",");
	        char *ips = strtok(NULL, ",");
	        char *prt = strtok(NULL, ",");
	        char *api = strtok(NULL, ",");
	        char *proto = strtok(NULL, ",");
	        char *cid = strtok(NULL, ",");
	        char *usr = strtok(NULL, ",");
	        char *pwd = strtok(NULL, ",");
	        char *topic = strtok(NULL, ",");
	        char *ret = strtok(NULL, "\r\n"); // <--- IL NUOVO PARAMETRO ALLA FINE

		if (apn && strcmp(apn, "*") != 0)
			strncpy(sys_cfg.apn_modem, apn, 31);
		if (ips && strcmp(ips, "*") != 0)
			strncpy(sys_cfg.ip_server, ips, 63);
		if (prt)
			sys_cfg.porta_server = atoi(prt);
		if (api && strcmp(api, "*") != 0)
			strncpy(sys_cfg.api_key, api, 63);

		if (proto)
			sys_cfg.protocollo_invio = atoi(proto);
		if (cid && strcmp(cid, "*") != 0)
			strncpy(sys_cfg.mqtt_client_id, cid, 63);
		else
			memset(sys_cfg.mqtt_client_id, 0, 64);
		if (usr && strcmp(usr, "*") != 0)
			strncpy(sys_cfg.mqtt_user, usr, 63);
		else
			memset(sys_cfg.mqtt_user, 0, 64);
		if (pwd && strcmp(pwd, "*") != 0)
			strncpy(sys_cfg.mqtt_pass, pwd, 63);
		else
			memset(sys_cfg.mqtt_pass, 0, 64);
		if (topic && strcmp(topic, "*") != 0)
		            strncpy(sys_cfg.mqtt_topic, topic, 63);
		        else
		            memset(sys_cfg.mqtt_topic, 0, 64);

		        if (ret)
		            sys_cfg.mqtt_retain = atoi(ret); // <--- SALVA IN MEMORIA

		Save_Config_To_FRAM();

	} else if (strncmp(clean, "CMD:SRV2,", 9) == 0) {
		strtok((char*) clean, ",");
		char *en2 = strtok(NULL, ",");
		char *ip2 = strtok(NULL, ",");
		char *p2 = strtok(NULL, ",");
		char *ap2 = strtok(NULL, "\r\n");

		if (en2)
			sys_cfg.server2_en = atoi(en2);
		if (ip2 && strcmp(ip2, "*") != 0)
			strncpy(sys_cfg.ip_server2, ip2, 63);
		else
			memset(sys_cfg.ip_server2, 0, 64);
		if (p2)
			sys_cfg.porta_server2 = atoi(p2);
		if (ap2 && strcmp(ap2, "*") != 0)
			strncpy(sys_cfg.api_key2, ap2, 63);
		else
			memset(sys_cfg.api_key2, 0, 64);

		Save_Config_To_FRAM();
		HAL_UART_Transmit(&huart2,
				(uint8_t*) "\r\n[SYS] Impostazioni Server 2 Salvate!\r\n", 40,
				100);

	} else if (strncmp(clean, "CMD:CFG_CH", 10) == 0) {
		char dbg_msg[64];
		sprintf(dbg_msg, "\r\n[DBG] 1. Inizio Parsing CFG_CH...\r\n");
		HAL_UART_Transmit(&huart2, (uint8_t*) dbg_msg, strlen(dbg_msg), 100);

		int ch = clean[10] - '0';
		if (ch >= 1 && ch <= 4) {
			sprintf(dbg_msg, "[DBG] 2. Estraggo parametro 'enabled'\r\n");
			HAL_UART_Transmit(&huart2, (uint8_t*) dbg_msg, strlen(dbg_msg),
					100);
			char *t = strtok(clean + 12, ",");
			if (t)
				sys_cfg.canali_A[ch - 1].enabled = atoi(t);

			sprintf(dbg_msg, "[DBG] 3. Estraggo parametro 'tipo'\r\n");
			HAL_UART_Transmit(&huart2, (uint8_t*) dbg_msg, strlen(dbg_msg),
					100);
			t = strtok(NULL, ",");
			if (t)
				sys_cfg.canali_A[ch - 1].tipo = atoi(t);

			sprintf(dbg_msg, "[DBG] 4. Estraggo float 'offset'\r\n");
			HAL_UART_Transmit(&huart2, (uint8_t*) dbg_msg, strlen(dbg_msg),
					100);
			t = strtok(NULL, ",");
			if (t)
				sys_cfg.canali_A[ch - 1].offset = atof(t);

			sprintf(dbg_msg, "[DBG] 5. Estraggo float 'fondo_scala'\r\n");
			HAL_UART_Transmit(&huart2, (uint8_t*) dbg_msg, strlen(dbg_msg),
					100);
			t = strtok(NULL, ",");
			if (t)
				sys_cfg.canali_A[ch - 1].fondo_scala = atof(t);

			sprintf(dbg_msg, "[DBG] 6. Estraggo float 'offset_lettura'\r\n");
			HAL_UART_Transmit(&huart2, (uint8_t*) dbg_msg, strlen(dbg_msg),
					100);
			t = strtok(NULL, ",");
			if (t)
				sys_cfg.canali_A[ch - 1].offset_lettura = atof(t);

			sprintf(dbg_msg, "[DBG] 6.5. Estraggo parametro 'warmup'\r\n");
			HAL_UART_Transmit(&huart2, (uint8_t*) dbg_msg, strlen(dbg_msg),
					100);
			t = strtok(NULL, ",");
			if (t)
				sys_cfg.canali_A[ch - 1].warmup_sec = atoi(t);

			sprintf(dbg_msg, "[DBG] 7. Salvo dati in memoria FRAM...\r\n");
			HAL_UART_Transmit(&huart2, (uint8_t*) dbg_msg, strlen(dbg_msg),
					100);
			Save_Config_To_FRAM();

			sprintf(dbg_msg,
					"[DBG] 8. FRAM Ok. Accendo hardware sensori...\r\n");
			HAL_UART_Transmit(&huart2, (uint8_t*) dbg_msg, strlen(dbg_msg),
					100);
			Applica_Stato_Sensori();

			sprintf(dbg_msg, "[DBG] 9. FINE CFG_CH. Operazione conclusa!\r\n");
			HAL_UART_Transmit(&huart2, (uint8_t*) dbg_msg, strlen(dbg_msg),
					100);
		}
	} else if (strncmp(clean, "CMD:CFG_CAL,", 12) == 0 || strncmp(clean, "CMD:CAL,", 8) == 0) {

			char dbg_msg[128];
			sprintf(dbg_msg, "\r\n[DBG] Ricevuta Calibrazione Service: %s\r\n", clean);
			HAL_UART_Transmit(&huart2, (uint8_t*) dbg_msg, strlen(dbg_msg), 100);

			char *t;
			if (strncmp(clean, "CMD:CFG_CAL,", 12) == 0) t = strtok(clean + 12, ",");
			else t = strtok(clean + 8, ",");

			if (t) sys_cfg.cal_offset[0] = atof(t);
			t = strtok(NULL, ",");
			if (t) sys_cfg.cal_gain[0] = atof(t);
			t = strtok(NULL, ",");
			if (t) sys_cfg.cal_offset[1] = atof(t);
			t = strtok(NULL, ",");
			if (t) sys_cfg.cal_gain[1] = atof(t);
			t = strtok(NULL, ",");
			if (t) sys_cfg.cal_offset[2] = atof(t);
			t = strtok(NULL, ",");
			if (t) sys_cfg.cal_gain[2] = atof(t);
			t = strtok(NULL, ",");
			if (t) sys_cfg.cal_offset[3] = atof(t);
			t = strtok(NULL, ",");
			if (t) sys_cfg.cal_gain[3] = atof(t);
			t = strtok(NULL, ",");
			if (t) sys_cfg.cal_vbat_offset = atof(t);
			t = strtok(NULL, ",");
			if (t) sys_cfg.cal_vbat_gain = atof(t);

			Save_Config_To_FRAM();
			HAL_UART_Transmit(&huart2, (uint8_t*) "\r\n[SYS] Parametri Service SALVATI in FRAM!\r\n", 44, 100);


	} else if (strncmp(clean, "CMD:SET_TIME", 12) == 0) {
		int y, mo, d, h, mi, s;
		if (sscanf(clean, "CMD:SET_TIME,%d,%d,%d,%d,%d,%d", &y, &mo, &d, &h,
				&mi, &s) == 6) {
			RTC_TimeTypeDef sTime = { 0 };
			sTime.Hours = h;
			sTime.Minutes = mi;
			sTime.Seconds = s;
			HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
			RTC_DateTypeDef sDate = { 0 };
			sDate.Year = y % 100;
			sDate.Month = mo;
			sDate.Date = d;
			HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BIN);
			prossimo_log_epoch = 0;
			prossimo_invio_epoch = 0;
			fase_warmup = 0;
			sys_cfg.rtc_sincronizzato = 1;
		}
	} else if (strncmp(clean, "CMD:CFG_D", 9) == 0 && clean[9] >= '1'
			&& clean[9] <= '6') {
		int idx = clean[9] - '0' - 1;
		char *t = strtok(clean + 11, ",");
		if (t)
			sys_cfg.canali_D[idx].modo = atoi(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.canali_D[idx].peso_impulso = atof(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.canali_D[idx].unita_tempo = atoi(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.canali_D[idx].molt_tot = atof(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.canali_D[idx].pin_dir = atoi(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.canali_D[idx].logica_dir = atoi(t);

		// --- PROTEZIONE ANTI-CAPRA (BACKEND) ---
		// 1. Evita che un canale usi se stesso come pin di direzione
		if (sys_cfg.canali_D[idx].pin_dir == (idx + 1)) {
			sys_cfg.canali_D[idx].pin_dir = 0;
		}
		// 2. Se sta diventando Contatore, verifica che non sia gia' usato come DIR da un altro contatore
		if (sys_cfg.canali_D[idx].modo == 1) {
			for (int j = 0; j < 6; j++) {
				if (j != idx && sys_cfg.canali_D[j].modo == 1
						&& sys_cfg.canali_D[j].pin_dir == (idx + 1)) {
					sys_cfg.canali_D[idx].modo = 0; // Conflitto: forzo a OFF in silenzio
					break;
				}
			}
		}
		// ---------------------------------------

		Save_Config_To_FRAM();
		Applica_Stato_Sensori();
	} else if (strncmp(clean, "CMD:CFG_LOG", 11) == 0) {
			char *t = strtok(clean + 12, ",");
			if (t) {
				uint32_t min = atol(t);
				if (min == 99) {
					sys_cfg.intervallo_campionamento_ms = 10000; // Valore speciale 10 SECONDI
				} else {
					if (min == 0) min = 1;
					sys_cfg.intervallo_campionamento_ms = min * 60000;
				}
			}
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.modo_lavoro = atoi(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.mnf_abilitato = atoi(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.mnf_ora_inizio = atoi(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.mnf_ora_fine = atoi(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.mnf_intervallo = atoi(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.picco_abilitato = atoi(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.picco_soglia = atof(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.picco_campioni = atoi(t);
		for (int i = 0; i < 6; i++) {
			t = strtok(NULL, ",");
			if (t)
				sys_cfg.canali_D[i].modo = atoi(t);
		}
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.usa_ora_locale = atoi(t);
		Save_Config_To_FRAM();
		Applica_Stato_Sensori();
	} else if (strncmp(clean, "CMD:CFG_TRACE,", 14) == 0) {
		char *t = strtok(clean + 14, ",");
		if (t)
			sys_cfg.trace_mode = atoi(t);
		Save_Config_To_FRAM();
		if (sys_cfg.trace_mode)
			HAL_UART_Transmit(&huart3,
					(uint8_t*) "\r\n[SYS] Modalita' TRACE ATTIVATA!\r\n", 35,
					100);
	} else if (strncmp(clean, "CMD:CFG_MB,", 11) == 0) {
			uint32_t old_baud = sys_cfg.mb_baudrate;
			uint8_t old_par = sys_cfg.mb_parity;
			uint8_t old_stop = sys_cfg.mb_stopbits;
			char *t = strtok(clean + 11, ",");
			if (t) sys_cfg.mb_baudrate = atol(t);
			t = strtok(NULL, ",");
			if (t) sys_cfg.mb_parity = atoi(t);
			t = strtok(NULL, ",");
			if (t) sys_cfg.mb_stopbits = atoi(t);
			t = strtok(NULL, ","); // Scarta un campo vuoto se c'era
			t = strtok(NULL, ",");
			if (t) sys_cfg.mb_timeout_ms = atoi(t);
			t = strtok(NULL, ",");
			if (t) sys_cfg.mb_warmup_sec = atoi(t); // <--- SALVATAGGIO DA WEBSERVER

			Save_Config_To_FRAM();

				if (sys_cfg.mb_baudrate != old_baud || sys_cfg.mb_parity != old_par
						|| sys_cfg.mb_stopbits != old_stop) {
					HAL_UART_Transmit(&huart2, (uint8_t*) "\r\n[SYS] Rete Modbus aggiornata in FRAM. Verra' applicata al riavvio.\r\n", 68, 100);
				}
	} else if (strncmp(clean, "CMD:CFG_M", 9) == 0 && clean[9] >= '0' && clean[9] <= '9') {
			int idx = atoi(clean + 9) - 1;
			if (idx < 0 || idx >= 32) return;

			// Modifica geniale: Troviamo la prima virgola dinamicamente per non sbagliare mai!
			char *ptr = strchr(clean, ',');
			if (!ptr) return;

			char *t = strtok(ptr + 1, ",");
			if (t) sys_cfg.canali_M[idx].enabled = atoi(t);
			t = strtok(NULL, ",");
			if (t) sys_cfg.canali_M[idx].slave_id = atoi(t);
			t = strtok(NULL, ",");
			if (t) sys_cfg.canali_M[idx].funzione = atoi(t);
			t = strtok(NULL, ",");
			if (t) sys_cfg.canali_M[idx].registro = atoi(t);
			t = strtok(NULL, ",");
			if (t) sys_cfg.canali_M[idx].tipo_dato = atoi(t);
			t = strtok(NULL, ",");
			if (t) sys_cfg.canali_M[idx].plc_format = atoi(t);
			t = strtok(NULL, ",");
			if (t) sys_cfg.canali_M[idx].moltiplicatore = atof(t);
			t = strtok(NULL, ",");
			if (t) sys_cfg.canali_M[idx].offset = atof(t);

			Save_Config_To_FRAM();
			Applica_Stato_Sensori();


	} else if (strncmp(clean, "CMD:CFG_SMS,", 12) == 0) {
	    char *t = strtok(clean + 12, ",");
	    if (t) sys_cfg.abilita_sms = atoi(t);
	    t = strtok(NULL, ",");
	    if (t) {
	        int max_s = atoi(t);
	        if (max_s < 1) max_s = 10;
	        if (max_s > 100) max_s = 100;
	        sys_cfg.sms_max_giorno = (uint8_t)max_s;
	    }

    t = strtok(NULL, ",");
    if (t && strcmp(t, "*") != 0) strncpy(sys_cfg.telefono_1, t, 15); else memset(sys_cfg.telefono_1, 0, 16);
    t = strtok(NULL, ",");
    if (t && strcmp(t, "*") != 0) strncpy(sys_cfg.telefono_2, t, 15); else memset(sys_cfg.telefono_2, 0, 16);
    t = strtok(NULL, ",");
    if (t && strcmp(t, "*") != 0) strncpy(sys_cfg.telefono_3, t, 15); else memset(sys_cfg.telefono_3, 0, 16);

    for (int i = 0; i < 3; i++) {
        t = strtok(NULL, ","); if (t) sys_cfg.al_ch[i] = atoi(t);
        t = strtok(NULL, ","); if (t) sys_cfg.al_segno[i] = atoi(t);
        t = strtok(NULL, ","); if (t) sys_cfg.al_valore[i] = atof(t);
        t = strtok(NULL, ","); if (t) sys_cfg.al_campioni_on[i] = atoi(t);
        t = strtok(NULL, ","); if (t) sys_cfg.al_campioni_off[i] = atoi(t);
        t = strtok(NULL, ",");
        if (t && strcmp(t, "*") != 0) {
            strncpy(sys_cfg.al_testo[i], t, 39);
            sys_cfg.al_testo[i][39] = '\0';
        } else {
            memset(sys_cfg.al_testo[i], 0, 40);
        }
    }
    Save_Config_To_FRAM();
    HAL_UART_Transmit(&huart2, (uint8_t*) "\r\n[SYS] Configurazione SMS Avanzata salvata!\r\n", 47, 100);
	} else if (strncmp(clean, "CMD:CFG_TX", 10) == 0) {
		char *t = strtok(clean + 11, ",");
		if (t)
			sys_cfg.intervallo_invio_minuti = atoi(t);
		Save_Config_To_FRAM();
		prossimo_invio_epoch = 0;
	} else if (strncmp(clean, "CMD:SEND", 8) == 0) {
		HAL_UART_Transmit(&huart3,
				(uint8_t*) "\r\n[SYS] Richiesta INVIO MANUALE. Travaso memoria...\r\n",
				53, 100);
		Scarica_FRAM_Su_Flash();
		richiesta_invio_dati = 1;
		flag_invia_report = 1;
		forza_ntp_manuale = 1;
	} else if (strncmp(clean, "CMD:CSQ", 7) == 0) {
		richiesta_csq = 1;
		HAL_UART_Transmit(&huart3,
				(uint8_t*) "\r\n[SYS] Test CSQ richiesto. Accensione modem...\r\n",
				49, 100);
	} else if (strncmp(clean, "CMD:ABORT", 9) == 0) {
		richiesta_abort = 1;
	} else if (strncmp(clean, "CMD:CLEAR", 9) == 0) {
			FRAM_Write32(0x00, W25Q_LOG_START_ADDR);
			FRAM_Write32(0x10, W25Q_LOG_START_ADDR);
			FRAM_Write32(0x14, W25Q_LOG_START_ADDR); // <--- NUOVO: Formatta segnalibro Server 2
			FRAM_Write32(0x08, LOG_START_ADDR);
			FRAM_Write32(0x0C, 0);

			HAL_UART_Transmit(&huart3, (uint8_t*)"\r\n[SYS] Formattazione W25Q (Log) in corso...\r\n", 46, 100);

			W25Q_PrendiBus();
			// Format_Zone: Da 0x100000 (1MB) a 0x500000 (5MB)
			// Settori totali: 1024 settori da 4096 byte.
			for(uint32_t addr = W25Q_LOG_START_ADDR; addr < 0x500000; addr += 4096) {
				W25Q_EraseSector(addr);
				HAL_IWDG_Refresh(&hiwdg); // Vitale per non far crashare la CPU in 3 secondi
			}
			W25Q_RilasciaBus();

			HAL_UART_Transmit(&huart3,
				(uint8_t*) "\r\n[SYS] Memoria log azzerata fisicamente! RIAVVIO...\r\n", 55,
				100);
			HAL_Delay(500);
			NVIC_SystemReset();

	} else if (strncmp(clean, "CMD:FACTORY", 11) == 0) {
			HAL_UART_Transmit(&huart2, (uint8_t*)"\r\n[SYS] ATTENZIONE: FORMATTAZIONE TOTALE DI FABBRICA IN CORSO...\r\n", 66, 100);

			// 1. Uccidiamo la firma della FRAM per resettare tutti i parametri utente
			FRAM_Write32(0x04, 0x00000000);

			// 2. Pialla Log storici E cache firmware (Da 0 fino a 5 MegaByte)
			W25Q_PrendiBus();
			// Il loop si ferma prima di 0x500000, salvando Config FOTA e ESP32 FOTA
			for(uint32_t addr = 0x000000; addr < 0x500000; addr += 4096) {
				W25Q_EraseSector(addr);
				HAL_IWDG_Refresh(&hiwdg); // Accarezza il cane ogni 4KB per non farsi mordere
			}
			W25Q_RilasciaBus();

			HAL_UART_Transmit(&huart2, (uint8_t*)"\r\n[SYS] Macchina piallata a zero. Addio.\r\n", 42, 100);
			HAL_Delay(1000);
			HAL_NVIC_SystemReset();

	} else if (strncmp(clean, "CMD:RST_TOT,", 12) == 0) {
		int ch = clean[12] - '1';
		if (ch >= 0 && ch <= 5) {
			richiesta_reset_tot[ch] = 1;
		}

	} else if (strncmp(clean, "CMD:CFG_MATH,", 13) == 0) {
					char *t = strtok(clean + 13, ",");
					if (t) sys_cfg.math_en = atoi(t);

					t = strtok(NULL, ",");
					uint32_t p_hi = t ? strtoul(t, NULL, 10) : 0;
					t = strtok(NULL, ",");
					uint32_t p_lo = t ? strtoul(t, NULL, 10) : 0;
					sys_cfg.math_mask_p = ((uint64_t)p_hi << 32) | p_lo;

					t = strtok(NULL, ",");
					uint32_t n_hi = t ? strtoul(t, NULL, 10) : 0;
					t = strtok(NULL, ",");
					uint32_t n_lo = t ? strtoul(t, NULL, 10) : 0;
					sys_cfg.math_mask_n = ((uint64_t)n_hi << 32) | n_lo;

					// --- SCUDO BACKEND: MUTUA ESCLUSIONE ---
					if (sys_cfg.math_en == 1) {
						sys_cfg.av_en = 0; // Spegne il Flow Meter se accendi il Math
					}

					Save_Config_To_FRAM();


		// ---> INNESTO COMANDO AV <---
	} else if (strncmp(clean, "CMD:CFG_AV,", 11) == 0) {
			char *t = strtok(clean + 11, ",");
			if (t) sys_cfg.av_en = atoi(t);
			t = strtok(NULL, ",");
			if (t) sys_cfg.av_profilo = atoi(t);
			t = strtok(NULL, ",");
			if (t) sys_cfg.av_liv_src = atoi(t);
			t = strtok(NULL, ",");
			if (t) sys_cfg.av_vel_src = atoi(t);
			t = strtok(NULL, ",");
			if (t) sys_cfg.av_unit = atoi(t);

			t = strtok(NULL, ",");
			if (t) {
				uint8_t nuova_unita = atoi(t);
				if (sys_cfg.av_tot_unit == 0 && nuova_unita == 1) {
					current_log.math_tot *= 1000.0;
					Salva_Tot_Live_FRAM();
				} else if (sys_cfg.av_tot_unit == 1 && nuova_unita == 0) {
					current_log.math_tot /= 1000.0;
					Salva_Tot_Live_FRAM();
				}
				sys_cfg.av_tot_unit = nuova_unita;
			}

			t = strtok(NULL, ","); if (t) sys_cfg.av_dim1 = atof(t);
			t = strtok(NULL, ","); if (t) sys_cfg.av_dim2 = atof(t);
			t = strtok(NULL, ","); if (t) sys_cfg.av_dim3 = atof(t);
			t = strtok(NULL, ","); if (t) sys_cfg.av_dim4 = atof(t);
			t = strtok(NULL, ","); if (t) sys_cfg.av_sens_off = atof(t);
			t = strtok(NULL, ","); if (t) sys_cfg.av_sludge = atof(t);
			t = strtok(NULL, ","); if (t) sys_cfg.av_calib = atof(t);

			// --- SCUDO BACKEND: MUTUA ESCLUSIONE ---
			if (sys_cfg.av_en == 1 || sys_cfg.av_en == 2) {
				sys_cfg.math_en = 0; // Spegne il Canale Matematico Classico
			}

			Save_Config_To_FRAM();
			HAL_UART_Transmit(&huart2, (uint8_t*)"\r\n[SYS] Parametri Area-Velocita' SALVATI!\r\n", 43, 100);


					// ---> INNESTO RICEZIONE TABELLA LIBERA <---
					} else if (strncmp(clean, "CMD:CFG_AV_TAB,", 15) == 0) {
						char *t = strtok(clean + 15, ",");
						for (int i = 0; i < 10; i++) {
							if (t) sys_cfg.av_free_h[i] = atof(t);
							t = strtok(NULL, ",");
							if (t) sys_cfg.av_free_w[i] = atof(t);
							t = strtok(NULL, ",");
						}
						Save_Config_To_FRAM();
						HAL_UART_Transmit(&huart2, (uint8_t*)"\r\n[SYS] Tabella Geometria Libera (10 Punti) SALVATA!\r\n", 54, 100);
					// ------------------------------------------

	} else if (strncmp(clean, "CMD:RST_MATH", 12) == 0) {
		richiesta_reset_math = 1;
	} else if (strncmp(clean, "CMD:CFG_MNF_CH,", 15) == 0) {
		char *t = strtok(clean + 15, ",");
		if (t)
			sys_cfg.mnf_mask_A[0] = atoi(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.mnf_mask_A[1] = atoi(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.mnf_mask_A[2] = atoi(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.mnf_mask_A[3] = atoi(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.mnf_mask_D[0] = atoi(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.mnf_mask_D[1] = atoi(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.mnf_mask_D[2] = atoi(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.mnf_mask_D[3] = atoi(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.mnf_mask_D[4] = atoi(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.mnf_mask_D[5] = atoi(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.mnf_mask_math = atoi(t);
		for (int i = 0; i < 32; i++) {
			t = strtok(NULL, ",");
			if (t)
				sys_cfg.mnf_mask_M[i] = atoi(t);

		}
		Save_Config_To_FRAM();

	} else if (strncmp(clean, "CMD:CFG_OUT,", 12) == 0) {
		char *t = strtok(clean + 12, ",");
		for (int i = 0; i < 6; i++) {
			if (t)
				sys_cfg.out_mirror[i] = atoi(t);
			t = strtok(NULL, ",");
		}
		Save_Config_To_FRAM();
		HAL_UART_Transmit(&huart2,
				(uint8_t*) "\r\n[SYS] Uscite Digitali configurate!\r\n", 38,
				100);

	} else if (strncmp(clean, "CMD:CFG_MBS,", 12) == 0) {
		char *t = strtok(clean + 12, ",");
		if (t)
			sys_cfg.mbs_en = atoi(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.mbs_id = atoi(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.mbs_baud = atol(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.mbs_par = atoi(t);
		t = strtok(NULL, ",");
		if (t)
			sys_cfg.mbs_stop = atoi(t);

		Save_Config_To_FRAM();
				HAL_UART_Transmit(&huart2,
						(uint8_t*) "\r\n[SYS] Modbus SLAVE salvato in FRAM. Verra' applicato al riavvio.\r\n", 68,
						100);

	} else if (strncmp(clean, "CMD:SPI_REQ", 11) == 0) {
		timer_spegnimento_esp = HAL_GetTick();
		Scarica_FRAM_Su_Flash();
		uint32_t flash_ptr = FRAM_Read32(0x00);
		uint32_t has_wrapped = FRAM_Read32(0x0C);
		char sync_buf[64];
		sprintf(sync_buf, "CMD:SPI_OK,%lu,%lu\r\n", has_wrapped, flash_ptr);
		HAL_UART_Transmit(&huart3, (uint8_t*) sync_buf, strlen(sync_buf), 100);
		HAL_UART_Transmit(&huart2, (uint8_t*) sync_buf, strlen(sync_buf), 100);
	} else if (strncmp(clean, "CMD:SYNC_REQ", 12) == 0) {
		static uint32_t ultimo_sync = 0;
		// ANTI-SPAM: Risponde al massimo 1 volta ogni 2 secondi, ignorando lo spam!
		if (HAL_GetTick() - ultimo_sync > 2000) {
			ultimo_sync = HAL_GetTick();
			Invia_Sync_a_ESP32();
		}
	} else if (strncmp(clean, "CMD:WIFI,", 9) == 0) {
		wifi_client_connesso = (clean[9] == '1') ? 1 : 0;
	}
}


uint8_t Batteria_Esterna_Presente(void) {
	return (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_8) == GPIO_PIN_RESET) ? 1 : 0;
}

void Applica_Stato_Sensori(void) {
	uint8_t on = (esp_abilitato || sys_cfg.modo_lavoro > 0 || fase_warmup || (timer_scudo_mbs > 0) || mdm_task_active || richiesta_invio_dati || richiesta_invio_sms || richiesta_csq);
	static uint8_t master_avviato = 0; // Memoria sicura per l'avvio della UART

	if (on) {
		// --- 1. CALCOLO SECONDI MANCANTI AL LOG ---
		uint32_t t_mancante = 0;
		if (fase_warmup == 1) {
						RTC_DateTypeDef sD = {0};
						RTC_TimeTypeDef sT = {0};
						HAL_RTC_GetTime(&hrtc, &sT, RTC_FORMAT_BIN);
						HAL_RTC_GetDate(&hrtc, &sD, RTC_FORMAT_BIN);
			uint32_t now = rtc_to_epoch(sD.Year, sD.Month, sD.Date, sT.Hours, sT.Minutes, sT.Seconds);
			if (prossimo_log_epoch > now) t_mancante = prossimo_log_epoch - now;
		}

		// --- 2. VALUTAZIONE PIN MODBUS ---
				uint8_t mb_accendere = 0;
				if (sys_cfg.mbs_en == 1) mb_accendere = 1;
				else {
					uint8_t nodi_mb = 0;
					for (int i = 0; i < 32; i++) {
						if (sys_cfg.canali_M[i].enabled) nodi_mb++;
					}
					if (nodi_mb > 0) {
						if (fase_warmup == 0 || t_mancante <= (sys_cfg.mb_warmup_sec + (nodi_mb / 4))) {
							mb_accendere = 1;
						}
					}
				}

		HAL_GPIO_WritePin(GPIOE, PE2_RS485_PWR_Pin, mb_accendere ? GPIO_PIN_SET : GPIO_PIN_RESET);

		// Accensione sicura UART1
				if (mb_accendere && (!master_avviato || huart1.Instance == NULL)) {
					huart1.Instance = USART1;
					huart1.gState = HAL_UART_STATE_RESET; // Forza la riconnessione fisica dei pin TX/RX dopo il Letargo
					huart1.Init.BaudRate = (sys_cfg.mb_baudrate > 0) ? sys_cfg.mb_baudrate : 9600;
					huart1.Init.WordLength = UART_WORDLENGTH_8B;
					huart1.Init.StopBits = (sys_cfg.mb_stopbits == 2) ? UART_STOPBITS_2 : UART_STOPBITS_1;
					huart1.Init.Parity = (sys_cfg.mb_parity == 1) ? UART_PARITY_EVEN : ((sys_cfg.mb_parity == 2) ? UART_PARITY_ODD : UART_PARITY_NONE);
					huart1.Init.Mode = UART_MODE_TX_RX;
					huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
					huart1.Init.OverSampling = UART_OVERSAMPLING_16;
					HAL_UART_Init(&huart1);
					HAL_NVIC_SetPriority(USART1_IRQn, 0, 0);
					HAL_NVIC_EnableIRQ(USART1_IRQn);
					mb_master_state = MB_IDLE;
					mb_rx_idx = 0;
					HAL_UART_Receive_IT(&huart1, (uint8_t*) &rx_byte_modbus, 1);
					master_avviato = 1;
				} else if (!mb_accendere && master_avviato) {
					if (huart1.Instance != NULL) HAL_UART_DeInit(&huart1);
					huart1.Instance = NULL;
					master_avviato = 0;
				}

				HAL_GPIO_WritePin(GPIOB, PB12_MODEM_EN_Pin, Batteria_Esterna_Presente() ? GPIO_PIN_SET : GPIO_PIN_RESET);
						HAL_GPIO_WritePin(GPIOB, PB0_VREF_EN_Pin, GPIO_PIN_SET);
						HAL_GPIO_WritePin(GPIOE, PE0_TPS_EN_Pin | GPIO_PIN_15, GPIO_PIN_SET);

		// --- 3. VALUTAZIONE PIN ANALOGICI (Scaglionati) ---
		uint8_t a_on[4] = {0, 0, 0, 0};
		for (int i = 0; i < 4; i++) {
			if (sys_cfg.canali_A[i].enabled) {
				if (fase_warmup == 0 || t_mancante <= sys_cfg.canali_A[i].warmup_sec) a_on[i] = 1;
			}
		}

		uint16_t pins_pwr[4] = { PE4_AIN1_PWR_Pin, PE5_AIN2_PWR_Pin, PE6_AIN3_PWR_Pin, PE7_AN4_PWR_Pin };
				for (int i = 0; i < 4; i++) {
					if (a_on[i]) {
						if (HAL_GPIO_ReadPin(GPIOE, pins_pwr[i]) == GPIO_PIN_RESET) {
							HAL_GPIO_WritePin(GPIOE, pins_pwr[i], GPIO_PIN_SET);
							HAL_Delay(50); // Sfalsa lo spunto del DC/DC 3.3V->24V di 50 ms
						}
					} else {
						HAL_GPIO_WritePin(GPIOE, pins_pwr[i], GPIO_PIN_RESET);
					}
				}

		HAL_GPIO_WritePin(GPIOE, PE11_SH1_EN_Pin, (a_on[0] && sys_cfg.canali_A[0].tipo == 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOE, PE12_SH2_EN_Pin, (a_on[1] && sys_cfg.canali_A[1].tipo == 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOE, PE13_SH3_EN_Pin, (a_on[2] && sys_cfg.canali_A[2].tipo == 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOE, PE14_SH4_EN_Pin, (a_on[3] && sys_cfg.canali_A[3].tipo == 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);

	} else {
			// --- SPEGNIMENTO COMPLETO LETARGO ---
			HAL_GPIO_WritePin(GPIOE, PE0_TPS_EN_Pin | PE4_AIN1_PWR_Pin | PE5_AIN2_PWR_Pin | PE6_AIN3_PWR_Pin | PE7_AN4_PWR_Pin | PE2_RS485_PWR_Pin | GPIO_PIN_15, GPIO_PIN_RESET);
			HAL_GPIO_WritePin(GPIOB, PB0_VREF_EN_Pin | PB12_MODEM_EN_Pin, GPIO_PIN_RESET);
			HAL_GPIO_WritePin(GPIOE, PE11_SH1_EN_Pin | PE12_SH2_EN_Pin | PE13_SH3_EN_Pin | PE14_SH4_EN_Pin, GPIO_PIN_RESET);
			if (huart1.Instance != NULL) { HAL_UART_DeInit(&huart1); huart1.Instance = NULL; }
			master_avviato = 0;
		}
}

	void Applica_Power_Management(void) {
			static uint8_t esp_stato_prec = 0;
			uint8_t on = (esp_abilitato || sys_cfg.modo_lavoro > 0 || fase_warmup || (timer_scudo_mbs > 0) || mdm_task_active || richiesta_invio_dati || richiesta_invio_sms || richiesta_csq);

			if (on) {
							if (Batteria_Esterna_Presente()) {
								HAL_GPIO_WritePin(GPIOB, PB12_MODEM_EN_Pin, GPIO_PIN_SET);
								HAL_Delay(15);
							} else {
								HAL_GPIO_WritePin(GPIOB, PB12_MODEM_EN_Pin, GPIO_PIN_RESET);
							}
							HAL_GPIO_WritePin(GPIOE, PE0_TPS_EN_Pin, GPIO_PIN_SET);
							if (esp_abilitato == 1 && esp_stato_prec == 0) {
								HAL_Delay(150);
							}
						}

			// 2. GESTIONE PULITA ESP32 (Scudo Anti-Zombie)
			if (esp_abilitato == 1) {
				if (esp_stato_prec == 0) {
					HAL_GPIO_WritePin(GPIOE, PE3_ESP_PWR_Pin, GPIO_PIN_SET);
					HAL_Delay(100);

					if (huart3.Instance == NULL || huart3.Instance == USART3) {
						MX_USART3_UART_Init();
						HAL_UART_Receive_IT(&huart3, (uint8_t*) &rx_byte_esp, 1);
					}

					for (int i = 0; i < 40; i++) {
						if (cmd_ready == 1) {
							static char comando_sicuro[256];
							strncpy(comando_sicuro, (char*) rx_buffer_esp, 255);
							comando_sicuro[255] = '\0';
							rx_idx_esp = 0;
							cmd_ready = 0;
							elabora_comando_esp(comando_sicuro);
						}
						HAL_Delay(100);
						HAL_IWDG_Refresh(&hiwdg);
					}
				}
			} else {
				if (esp_stato_prec == 1) {
					// SPEGNE LE ORECCHIE DELL'STM32 PRIMA DI TAGLIARE LA CORRENTE
					HAL_UART_AbortReceive(&huart3);
					HAL_UART_DeInit(&huart3);
					huart3.Instance = NULL; // Flag di sicurezza

					// ORA POSSIAMO SPEGNERE L'ESP32
					HAL_GPIO_WritePin(GPIOE, PE3_ESP_PWR_Pin, GPIO_PIN_RESET);
					wifi_client_connesso = 0;
				}
			}

			esp_stato_prec = esp_abilitato;

			// 3. Infine accendiamo i sensori pesanti a 24V
			Applica_Stato_Sensori();
		}
void Entra_In_Letargo(void) {

	// --- SCUDO ANTI-BLOCCO USCITE DIGITALI ---
	for (int o = 0; o < 6; o++) {
		if (out_state[o] == 1)
			return;
	}

	// --- SCUDO WAKE-UP MODBUS SLAVE (10 SECONDI) ---
	if (timer_scudo_mbs > 0 && (HAL_GetTick() - timer_scudo_mbs) < 3000) {
		return;
	}

	__HAL_DBGMCU_FREEZE_IWDG();

	HAL_RTC_WaitForSynchro(&hrtc);
		RTC_DateTypeDef sDate = {0};
		RTC_TimeTypeDef sTime = {0};
		HAL_RTC_GetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
		HAL_RTC_GetDate(&hrtc, &sDate, RTC_FORMAT_BIN);
	uint32_t adesso = rtc_to_epoch(sDate.Year, sDate.Month, sDate.Date,
			sTime.Hours, sTime.Minutes, sTime.Seconds);

	uint32_t anticipo_sveglia = Calcola_Warmup_Massimo();
		uint32_t tempo_al_log = 60;
		if (prossimo_log_epoch > adesso) {
			tempo_al_log = prossimo_log_epoch - adesso;
			if (tempo_al_log > (anticipo_sveglia + 1))
				tempo_al_log -= anticipo_sveglia;
		} else {
			return;
		}

	if (prossimo_invio_epoch <= adesso)
		return;
	uint32_t tempo_all_invio = prossimo_invio_epoch - adesso;
	uint32_t secondi_sleep =
			(tempo_al_log < tempo_all_invio) ? tempo_al_log : tempo_all_invio;

	if (secondi_sleep < 5)
		return;

	// ---> INIZIO DEBUG LETARGO DINAMICO <---
		char msg_letargo[128];
		sprintf(msg_letargo, "\r\n[SYS] LETARGO: Dormo per %lu sec (Sveglia anticipata di %lu sec per Warmup)\r\n",
				secondi_sleep, Calcola_Warmup_Massimo());
		HAL_UART_Transmit(&huart2, (uint8_t*) msg_letargo, strlen(msg_letargo), 100);

		// Se il Trace Mode è attivo, lo mandiamo anche alla pagina Web!
		if (sys_cfg.trace_mode == 1) {
			HAL_UART_Transmit(&huart3, (uint8_t*) msg_letargo, strlen(msg_letargo), 100);
		}
		// ---> FINE DEBUG <---



	HAL_NVIC_SetPriority(RTC_WKUP_IRQn, 0, 0);
	HAL_NVIC_EnableIRQ(RTC_WKUP_IRQn);

	// Spegniamo l'orologio della porta USB DFU che il bootloader lascia acceso
	__HAL_RCC_USB_OTG_FS_FORCE_RESET();
	for (volatile int nop = 0; nop < 2000; nop++) {
	}
	__HAL_RCC_USB_OTG_FS_RELEASE_RESET();
	__HAL_RCC_USB_OTG_FS_CLK_DISABLE();

	HAL_ADC_DeInit(&hadc1);
	HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1);


	HAL_UART_DeInit(&huart1);
	huart1.Instance = NULL; // <--- FONDAMENTALE PER FAR RIPARTIRE IL MASTER AL RISVEGLIO!
	HAL_UART_DeInit(&huart2);
	HAL_UART_DeInit(&huart3);
	HAL_UART_DeInit(&huart4);
	if (huart6.Instance != NULL) {
		HAL_UART_DeInit(&huart6);
		huart6.Instance = NULL;
	}

	GPIO_InitTypeDef GPIO_InitStruct_Z = { 0 };

	// 1. ISOLAMENTO TOTALE IN ANALOGICO (Il Muro di Gomma contro le dispersioni)
	GPIO_InitStruct_Z.Mode = GPIO_MODE_ANALOG;
	GPIO_InitStruct_Z.Pull = GPIO_NOPULL;

	// GPIOA: Salviamo SOLO i pin USB (PA11, PA12)
	GPIO_InitStruct_Z.Pin = GPIO_PIN_All & ~(GPIO_PIN_11 | GPIO_PIN_12);
	HAL_GPIO_Init(GPIOA, &GPIO_InitStruct_Z);

	float v_led_sleep = Batteria_Esterna_Presente() ? current_log.vbat_main : current_log.vbat_int;
	uint8_t allarme_in_letargo = (err_fram || err_spi || (v_led_sleep > 1.0f && v_led_sleep <= 3.0f) || tentativi_invio_falliti > 0 || allarme_picco_attivo || stato_allarme[0] || stato_allarme[1] || stato_allarme[2]) ? 1 : 0;

	// GPIOB: Salviamo VREF (PB0) e, se c'è un allarme attivo, anche LED3 (PB7)
	GPIO_InitStruct_Z.Pin = allarme_in_letargo ? (GPIO_PIN_All & ~(GPIO_PIN_0 | GPIO_PIN_7)) : (GPIO_PIN_All & ~(GPIO_PIN_0));
	HAL_GPIO_Init(GPIOB, &GPIO_InitStruct_Z);


	// GPIOC: Salviamo SOLO l'uscita DO6 (PC5)
	GPIO_InitStruct_Z.Pin = GPIO_PIN_All & ~(GPIO_PIN_5);
	HAL_GPIO_Init(GPIOC, &GPIO_InitStruct_Z);

	// GPIOH: Tutto in analogico
	GPIO_InitStruct_Z.Pin = GPIO_PIN_All;
	HAL_GPIO_Init(GPIOH, &GPIO_InitStruct_Z);

	// GPIOD: Salviamo Wakeups (PD3, PD8), Uscite Specchio DO (PD4,5,6,7,15) e Ingressi Contatori (PD9->14)
	GPIO_InitStruct_Z.Pin = GPIO_PIN_All
			& ~(GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7
					| GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11
					| GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);
	HAL_GPIO_Init(GPIOD, &GPIO_InitStruct_Z);

	// GPIOE: Salviamo SOLO i pin di accensione MOSFET (PE0->PE7, PE11->PE15)
	    // AGGIUNTO: Salviamo anche il CS1_W25Q_Pin per tenere la Flash addormentata!
		GPIO_InitStruct_Z.Pin = GPIO_PIN_All
				& ~(GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4
						| GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_11
						| GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15 | CS1_W25Q_Pin);
		HAL_GPIO_Init(GPIOE, &GPIO_InitStruct_Z);

	// ==========================================================
	// 2. ISOLAMENTO CAVO USB DFU (SOLO D- e D+) con Pull-Down
	// ==========================================================
	GPIO_InitTypeDef GPIO_USB_Safe = { 0 };
	GPIO_USB_Safe.Mode = GPIO_MODE_INPUT;
	GPIO_USB_Safe.Pull = GPIO_PULLDOWN;
	GPIO_USB_Safe.Pin = GPIO_PIN_11 | GPIO_PIN_12;
	HAL_GPIO_Init(GPIOA, &GPIO_USB_Safe);

	// 3. ANCORAGGIO MODBUS E TASTO WAKEUP A MASSA
	    GPIO_InitStruct_Z.Mode = GPIO_MODE_IT_RISING;
	    GPIO_InitStruct_Z.Pull = GPIO_PULLDOWN;
	    GPIO_InitStruct_Z.Pin = GPIO_PIN_3 | WAKEUP_Pin;
	    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct_Z);

	    HAL_NVIC_SetPriority(EXTI3_IRQn, 0, 0);
	    HAL_NVIC_EnableIRQ(EXTI3_IRQn); // <-- DEVE RIMANERE ABILITATO PER RISVEGLIARE IL CHIP

	    HAL_DBGMCU_DisableDBGStopMode();

	    // 4. SERRATURA MOSFET
	    	GPIO_InitStruct_Z.Mode = GPIO_MODE_OUTPUT_PP;
	    	GPIO_InitStruct_Z.Pull = GPIO_NOPULL;
	    	GPIO_InitStruct_Z.Speed = GPIO_SPEED_FREQ_LOW;
	    	GPIO_InitStruct_Z.Pin = PE0_TPS_EN_Pin | PE1_MODEM_PWR_Pin | PE3_ESP_PWR_Pin
	    			| PE2_RS485_PWR_Pin | PE4_AIN1_PWR_Pin | PE5_AIN2_PWR_Pin
	    			| PE6_AIN3_PWR_Pin | PE7_AN4_PWR_Pin | GPIO_PIN_15; // <-- Aggiunto PE15
	HAL_GPIO_Init(GPIOE, &GPIO_InitStruct_Z);
	HAL_GPIO_WritePin(GPIOE, GPIO_InitStruct_Z.Pin, GPIO_PIN_RESET);

	GPIO_InitStruct_Z.Pin = PB0_VREF_EN_Pin;
		HAL_GPIO_Init(GPIOB, &GPIO_InitStruct_Z);
		HAL_GPIO_WritePin(GPIOB, GPIO_InitStruct_Z.Pin, GPIO_PIN_RESET);

	HAL_GPIO_WritePin(GPIOB, PB0_VREF_EN_Pin, GPIO_PIN_RESET);
	HAL_I2C_DeInit(&hi2c1);

	HAL_DBGMCU_DisableDBGStopMode();
	//HAL_NVIC_DisableIRQ(EXTI3_IRQn);

	uint32_t epoch_fine_sleep = adesso + secondi_sleep;

	//while (esp_abilitato == 0 && richiesta_risveglio == 0) {
	while (esp_abilitato == 0 && richiesta_risveglio == 0 && timer_scudo_mbs == 0) {
		HAL_IWDG_Refresh(&hiwdg);

		HAL_RTC_WaitForSynchro(&hrtc);
		HAL_RTC_GetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
		HAL_RTC_GetDate(&hrtc, &sDate, RTC_FORMAT_BIN);
		uint32_t adesso_sleep = rtc_to_epoch(sDate.Year, sDate.Month,
				sDate.Date, sTime.Hours, sTime.Minutes, sTime.Seconds);

		if (adesso_sleep >= epoch_fine_sleep)
			break;

		uint32_t secondi_rimanenti = epoch_fine_sleep - adesso_sleep;
		uint32_t max_chunk = allarme_in_letargo ? 1 : 20;
		uint32_t sleep_chunk =
				(secondi_rimanenti > max_chunk) ? max_chunk : secondi_rimanenti;


		HAL_RTCEx_DeactivateWakeUpTimer(&hrtc);

		if (HAL_RTCEx_SetWakeUpTimer_IT(&hrtc, sleep_chunk,
				RTC_WAKEUPCLOCK_CK_SPRE_16BITS) == HAL_OK) {

			HAL_SuspendTick();
			__disable_irq();

			__HAL_RTC_WAKEUPTIMER_CLEAR_FLAG(&hrtc, RTC_FLAG_WUTF);
			__HAL_RTC_EXTI_CLEAR_FLAG(RTC_EXTI_LINE_WAKEUPTIMER_EVENT);
			EXTI->PR = 0xFFFFFFFF;

			for (int i = 0; i < 8; i++)
				NVIC->ICPR[i] = 0xFFFFFFFF;

			// ==========================================================
			// 1. ABILITAZIONE SVEGLIA GLOBALE (Se manca, l'RTC non sveglia la CPU)
			// ==========================================================
			HAL_NVIC_SetPriority(RTC_WKUP_IRQn, 0, 0);
			HAL_NVIC_EnableIRQ(RTC_WKUP_IRQn);

			// ==========================================================
			// 2. SPEGNIMENTO FISICO DEL PHY USB (Workaround Errata ST)
			// ==========================================================
			__HAL_RCC_USB_OTG_FS_CLK_ENABLE();
			volatile uint32_t dummy_usb = RCC->AHB2ENR;
			(void) dummy_usb;
			__asm("nop");
			__asm("nop");
			USB_OTG_FS->GCCFG |= (1 << 16); // Setta il bit PWRDWN (Spegne il PHY)
			__HAL_RCC_USB_OTG_FS_CLK_DISABLE();

			// ==========================================================
			// 3. SICUREZZA AGGIUNTIVA SU ADC FANTASMA E FLASH MEMORY
			// ==========================================================
			__HAL_RCC_ADC2_CLK_DISABLE();
			__HAL_RCC_ADC3_CLK_DISABLE();

			// Spegniamo la Flash Memory per risparmiare gli ultimi 500 uA
			PWR->CR |= PWR_CR_FPDS;

			// 🛏️ BUONANOTTE VERA
			HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON, PWR_STOPENTRY_WFI);

			__enable_irq();
		} else {
			for (volatile int nop = 0; nop < 100000; nop++) {
			}
		}

		RCC_OscInitTypeDef RCC_OscInitStruct = { 0 };
		RCC_ClkInitTypeDef RCC_ClkInitStruct = { 0 };
		RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
		RCC_OscInitStruct.HSEState = RCC_HSE_ON;
		RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
		RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
		RCC_OscInitStruct.PLL.PLLM = 25;
		RCC_OscInitStruct.PLL.PLLN = 336;
		RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
		RCC_OscInitStruct.PLL.PLLQ = 4;

		if (HAL_RCC_OscConfig(&RCC_OscInitStruct) == HAL_OK) {
			RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK
					| RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1
					| RCC_CLOCKTYPE_PCLK2;
			RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
			RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
			RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
			RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV4;
			HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5);
		}

		HAL_ResumeTick();
		HAL_IWDG_Refresh(&hiwdg);

		if (allarme_in_letargo) {
			HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_7); // Lampeggio 1s ON / 1s OFF di LED3 in Letargo
		}

		// ==========================================================
				// ⚡ RISVEGLIO LAMPO (Fast-Wakeup) - Impulsi in RAM e Specchi DO

				// ==========================================================
				if (richiesta_salvataggio_tot == 1) {
					// Il conteggio è già salvo in RAM! Gestiamo solo eventuali uscite specchio
					// e lasciamo richiesta_salvataggio_tot = 1 così salverà in FRAM a TPS acceso.
					uint8_t out_attive = 0;
					for (int o = 0; o < 6; o++) {
						if (out_state[o] == 1) out_attive = 1;
					}

					if (out_attive == 1) {
						uint32_t lampo_start = HAL_GetTick();
						while ((HAL_GetTick() - lampo_start) < 80) {
							uint8_t ancora_attive = 0;
							uint32_t now_tk = HAL_GetTick();
							for (int o = 0; o < 6; o++) {
								if (out_state[o] == 1) {
									if ((now_tk - out_timer[o]) >= 50) {
										uint16_t out_pin; GPIO_TypeDef *out_port;
										if (o == 0) { out_pin = GPIO_PIN_4; out_port = GPIOD; }
										else if (o == 1) { out_pin = GPIO_PIN_5; out_port = GPIOD; }
										else if (o == 2) { out_pin = GPIO_PIN_6; out_port = GPIOD; }
										else if (o == 3) { out_pin = GPIO_PIN_7; out_port = GPIOD; }
										else if (o == 4) { out_pin = GPIO_PIN_15; out_port = GPIOD; }
										else if (o == 5) { out_pin = GPIO_PIN_5; out_port = GPIOC; }
										HAL_GPIO_WritePin(out_port, out_pin, GPIO_PIN_RESET);
										out_state[o] = 0;
									} else { ancora_attive = 1; }
								}
							}
							if (ancora_attive == 0) break;
							HAL_IWDG_Refresh(&hiwdg);
						}
					}

					EXTI->PR = 0xFFFFFFFF; // <--- CANCELLA TUTTI GLI INTERRUPT!
					NVIC_ClearPendingIRQ(EXTI3_IRQn);
					NVIC_ClearPendingIRQ(EXTI9_5_IRQn);
					NVIC_ClearPendingIRQ(EXTI15_10_IRQn);
					continue; // Ritorna subito a dormire senza toccare l'I2C spento
				}
				// ==========================================================
			}

			__HAL_GPIO_EXTI_CLEAR_IT(0xFFFF);
			HAL_NVIC_EnableIRQ(EXTI3_IRQn);

			SystemClock_Config();
			HAL_ResumeTick();

			MX_GPIO_Init();

			// Rimette subito il CS in alta impedenza (la 10k esterna lo tiene HIGH)
									GPIO_InitTypeDef G_cs = { 0 };
									G_cs.Pin = CS1_W25Q_Pin;
									G_cs.Mode = GPIO_MODE_ANALOG;
									G_cs.Pull = GPIO_NOPULL;
									HAL_GPIO_Init(GPIOE, &G_cs);

						// Se c'è batteria esterna riaccende AP64500SP-13 prima di alimentare TPS e I2C
						if (Batteria_Esterna_Presente()) {
							HAL_GPIO_WritePin(GPIOB, PB12_MODEM_EN_Pin, GPIO_PIN_SET);
							HAL_Delay(10);
						}

						// Accendiamo SUBITO TPS e VREF prima di inizializzare l'I2C1 e toccare la FRAM!
						HAL_GPIO_WritePin(GPIOE, PE0_TPS_EN_Pin, GPIO_PIN_SET);
						HAL_GPIO_WritePin(GPIOB, PB0_VREF_EN_Pin, GPIO_PIN_SET);
						HAL_Delay(20);

			// Reset hardware pulito del bus I2C1 e riconnessione pin PB8/PB9
			__HAL_RCC_I2C1_FORCE_RESET();
			HAL_Delay(2);
			__HAL_RCC_I2C1_RELEASE_RESET();
			hi2c1.State = HAL_I2C_STATE_RESET;
			MX_I2C1_Init();

			MX_ADC1_Init();

			MX_USART2_UART_Init();
			HAL_UART_Receive_IT(&huart2, (uint8_t*) &rx_byte_debug, 1);

			// --- ACCENSIONE IMMEDIATA HARDWARE RS485 AL RISVEGLIO ---
			if (sys_cfg.mbs_en == 1) {
				HAL_GPIO_WritePin(GPIOE, PE2_RS485_PWR_Pin, GPIO_PIN_SET);
			}
			// --------------------------------------------------------

			if (sys_cfg.mbs_en == 1) {
				MX_USART6_UART_Init();

				// --- RIPRISTINO INTERRUPT SLAVE DOPO IL LETARGO ---
				HAL_NVIC_SetPriority(USART6_IRQn, 0, 0);
				HAL_NVIC_EnableIRQ(USART6_IRQn);
				// --------------------------------------------------

				HAL_UART_Receive_IT(&huart6, (uint8_t*) &rx_byte_mbs, 1);
			}

			if (sys_cfg.modem_abilitato == 1) {
				MX_UART4_Init();
				HAL_UART_Receive_IT(&huart4, (uint8_t*) &rx_byte_modem, 1);
			}

			MX_TIM3_Init();

			HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
			HAL_UART_Transmit(&huart2,
					(uint8_t*) "\r\n[SYS] Sveglia! Ripresa attivita'.\r\n", 37, 100);
		}

void Test_Memorie(void) {
	W25Q_PrendiBus();
	uint8_t cmd = 0x9F, id[3] = { 0 };
	HAL_GPIO_WritePin(GPIOE, CS1_W25Q_Pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(&hspi1, &cmd, 1, 100);
	HAL_SPI_Receive(&hspi1, id, 3, 100);
	HAL_GPIO_WritePin(GPIOE, CS1_W25Q_Pin, GPIO_PIN_SET);
	W25Q_RilasciaBus();
}

void FRAM_Write32(uint16_t mem_addr, uint32_t val) {
	uint8_t data[4];
	data[0] = (val >> 24) & 0xFF;
	data[1] = (val >> 16) & 0xFF;
	data[2] = (val >> 8) & 0xFF;
	data[3] = val & 0xFF;
	HAL_I2C_Mem_Write(&hi2c1, FRAM_ADDR, mem_addr, I2C_MEMADD_SIZE_16BIT, data,
			4, 100);
}

uint32_t FRAM_Read32(uint16_t mem_addr) {
	uint8_t data[4];
	if (HAL_I2C_Mem_Read(&hi2c1, FRAM_ADDR, mem_addr, I2C_MEMADD_SIZE_16BIT,
			data, 4, 100) == HAL_OK)
		return (data[0] << 24) | (data[1] << 16) | (data[2] << 8) | data[3];
	return 0;
}

void Save_Config_To_FRAM(void) {
	sys_cfg.crc = Calcola_CRC32((uint8_t*) &sys_cfg, sizeof(SystemConfig) - 4);

	uint8_t *dati = (uint8_t*)&sys_cfg;
	uint16_t addr = 0x0020;
	uint16_t rimanenti = sizeof(SystemConfig);

	while (rimanenti > 0) {
		uint16_t chunk = (rimanenti > 32) ? 32 : rimanenti;
		HAL_I2C_Mem_Write(&hi2c1, FRAM_ADDR, addr, I2C_MEMADD_SIZE_16BIT, dati, chunk, 100);
		HAL_Delay(5); // Pausa vitale per far respirare la memoria hardware
		addr += chunk;
		dati += chunk;
		rimanenti -= chunk;
		HAL_IWDG_Refresh(&hiwdg); // Accarezziamo il watchdog per evitare reset
	}
}

void Load_Config_From_FRAM(void) {
	HAL_I2C_Mem_Read(&hi2c1, FRAM_ADDR, 0x0020, I2C_MEMADD_SIZE_16BIT,
			(uint8_t*) &sys_cfg, sizeof(SystemConfig), 1000);

	uint32_t crc_calcolato = Calcola_CRC32((uint8_t*) &sys_cfg,
			sizeof(SystemConfig) - 4);

	// --- STAMPA DI DEBUG DEL CRC ---
	char dbg_crc[100];
	sprintf(dbg_crc,
			"\r\n[SYS] CRC Letto da FRAM: %lu | CRC Calcolato: %lu\r\n",
			sys_cfg.crc, crc_calcolato);
	HAL_UART_Transmit(&huart2, (uint8_t*) dbg_crc, strlen(dbg_crc), 100);
	// -------------------------------

	if (sys_cfg.crc != crc_calcolato) {
		HAL_UART_Transmit(&huart2,
				(uint8_t*) "[SYS] ATTENZIONE: CRC ERRATO! Ripristino i valori di Fabbrica...\r\n",
				66, 100);
		FRAM_Write32(0x04, 0x00000000);
		Check_First_Boot();
		return;
	}

	HAL_UART_Transmit(&huart2,
			(uint8_t*) "[SYS] CRC OK! Configurazione caricata con successo.\r\n",
			53, 100);

	if (sys_cfg.intervallo_campionamento_ms < 10000 || sys_cfg.intervallo_campionamento_ms > 3600000)
		sys_cfg.intervallo_campionamento_ms = 60000;

	// --- AUTO-ALLINEAMENTO NUOVI PARAMETRI SMS (SE LA FRAM AVEVA 0) ---
	if (sys_cfg.sms_max_giorno < 1 || sys_cfg.sms_max_giorno > 100) sys_cfg.sms_max_giorno = 10;
	for (int i = 0; i < 3; i++) {
		if (sys_cfg.al_campioni_on[i] < 1) sys_cfg.al_campioni_on[i] = 1;
		if (sys_cfg.al_campioni_off[i] < 1) sys_cfg.al_campioni_off[i] = 1;
	}


		// --- DEFAULT NUMERO SMS ---
		if (sys_cfg.sms_max_giorno < 1 || sys_cfg.sms_max_giorno > 100) sys_cfg.sms_max_giorno = 10;
		for (int i = 0; i < 3; i++) {
			if (sys_cfg.al_campioni_on[i] < 1) sys_cfg.al_campioni_on[i] = 1;
			if (sys_cfg.al_campioni_off[i] < 1) sys_cfg.al_campioni_off[i] = 1;
		}
	}

void Salva_Tot_Live_FRAM(void) {
	LiveTot lt;
	for (int i = 0; i < 6; i++) {
		lt.tot[i] = current_log.totalizzatore[i];
		lt.tot_neg[i] = current_log.totalizzatore_neg[i];
	}
	lt.math_tot = current_log.math_tot;
	lt.crc = Calcola_CRC32((uint8_t*) &lt, sizeof(LiveTot) - 4);

	// Scrittura spostata a 0x0920 per far spazio ai dati FLOW!
	HAL_I2C_Mem_Write(&hi2c1, FRAM_ADDR, 0x0920, I2C_MEMADD_SIZE_16BIT, (uint8_t*) &lt, sizeof(LiveTot), 100);
}

// Carica i totalizzatori dalla zona "Live" (da chiamare solo al boot)
void Ripristina_Totalizzatori(void) {
	LiveTot lt;
	// Lettura spostata a 0x0920
	HAL_I2C_Mem_Read(&hi2c1, FRAM_ADDR, 0x0920, I2C_MEMADD_SIZE_16BIT, (uint8_t*) &lt, sizeof(LiveTot), 100);
	uint32_t crc_calc = Calcola_CRC32((uint8_t*) &lt, sizeof(LiveTot) - 4);

	if (lt.crc == crc_calc && lt.crc != 0) { // Controlla che il CRC sia valido
		for (int i = 0; i < 6; i++) {
			current_log.totalizzatore[i] = lt.tot[i];
			current_log.totalizzatore_neg[i] = lt.tot_neg[i];
		}
		current_log.math_tot = lt.math_tot;
		HAL_UART_Transmit(&huart2,
				(uint8_t*) "\r\n[SYS] Totalizzatori LIVE ripristinati!\r\n", 42,
				100);
	} else {
		HAL_UART_Transmit(&huart2,
				(uint8_t*) "\r\n[SYS] Nessun dato LIVE trovato, parto da 0.\r\n",
				46, 100);
	}
}

void Check_First_Boot(void) {
	uint32_t magic = FRAM_Read32(0x04);
	if (magic == MAGIC_WORD) return;

	FRAM_Write32(0x00, W25Q_LOG_START_ADDR);
	FRAM_Write32(0x10, W25Q_LOG_START_ADDR);
	FRAM_Write32(0x14, W25Q_LOG_START_ADDR); // <--- NUOVO: Segnalibro Server 2 di Fabbrica
	FRAM_Write32(0x08, LOG_START_ADDR);

	// --- PIALLATA TOTALE DI FABBRICA REALE E ASSOLUTA ---
	memset(&sys_cfg, 0, sizeof(SystemConfig));

	strcpy(sys_cfg.versione_fw, "v3.1");
	strcpy(sys_cfg.apn_modem, "WSIM");
	sys_cfg.intervallo_campionamento_ms = 60000;
	sys_cfg.modo_lavoro = 0;
	sys_cfg.intervallo_invio_minuti = 60;
	sys_cfg.mb_baudrate = 9600;
	sys_cfg.modem_abilitato = 1;
	sys_cfg.mb_timeout_ms = 1000;
	sys_cfg.mb_warmup_sec = 10;

	// === IMPOSTAZIONI SERVER DI DEFAULT ===
	strcpy(sys_cfg.ip_server, "industrial.api.ubidots.com"); // <-- IL TUO INDIRIZZO
	sys_cfg.porta_server = 443;                                // <-- LA TUA PORTA
	strcpy(sys_cfg.api_key, "BBUS-UenMBnQcmuDBjkDpObfiG0DnviBN9U");           // <-- IL TUO TOKEN

	// Default anche per MQTT se necessario
	sys_cfg.protocollo_invio = 0; // 0 = HTTP, 1 = MQTT
	strcpy(sys_cfg.mqtt_client_id, "datanello_2608944707");
	sys_cfg.mqtt_retain = 1;      // <--- AGGIUNTA: Retain attivato di default!

	// === DEFAULT NUOVI PARAMETRI SMS ===
	sys_cfg.sms_max_giorno = 10;
	for (int i = 0; i < 3; i++) {
		sys_cfg.al_campioni_on[i] = 1;
		sys_cfg.al_campioni_off[i] = 1;
	}

	Save_Config_To_FRAM();
	FRAM_Write32(0x04, MAGIC_WORD);

}

void Scarica_FRAM_Su_Flash(void) {
	uint32_t f_ptr = LOG_START_ADDR;
	uint32_t f_end = FRAM_Read32(0x08);
	uint32_t s_ptr = FRAM_Read32(0x00);

	if (s_ptr < W25Q_LOG_START_ADDR)
		s_ptr = W25Q_LOG_START_ADDR;

	// Protezione puntatore FRAM impazzito
	if (f_ptr >= f_end || f_end > 32000) {
		if (f_end > 32000) FRAM_Write32(0x08, LOG_START_ADDR); // Cura il sintomo
		return;
	}

	HAL_UART_Transmit(&huart2,
			(uint8_t*) "\r\n[SYS] Svuotamento buffer FRAM su Flash...\r\n", 45,
			100);
	W25Q_PrendiBus();
	if (sys_cfg.trace_mode == 1)
		HAL_UART_Transmit(&huart3,
				(uint8_t*) "\r\n[SYS] Svuotamento buffer FRAM su Flash...\r\n",
				45, 100);

	while (f_ptr < f_end) {
		LogRecord t;
		HAL_I2C_Mem_Read(&hi2c1, FRAM_ADDR, f_ptr, I2C_MEMADD_SIZE_16BIT,
				(uint8_t*) &t, sizeof(LogRecord), 100);

		// --- INIZIO SCUDO ANTI-FANTASMI E DATE SFASATE (AUTO-RIPARANTE) ---
				uint32_t calc_crc = Calcola_CRC32((uint8_t*) &t, sizeof(LogRecord) - 4);
				if (t.crc != calc_crc || t.timestamp == 0xFFFFFFFF || t.timestamp < 1704067200) {
					char msg[80];
					sprintf(msg, "[MEM] Record FRAM corrotto (0x%04lX). Lo scarto e continuo!\r\n", f_ptr);
					HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), 100);
					if (sys_cfg.trace_mode == 1) HAL_UART_Transmit(&huart3, (uint8_t*)msg, strlen(msg), 100);

					f_ptr += sizeof(LogRecord); // Muovo il puntatore di lettura in avanti
					continue; // Salto la scrittura in Flash e passo al prossimo dato!
				}
				// --- FINE SCUDO ---

		if (s_ptr >= W25Q_MAX_ADDRESS) {
			s_ptr = W25Q_LOG_START_ADDR;
			FRAM_Write32(0x0C, 1);
		}

		// --- FORMATTAZIONE INTELLIGENTE ---
		uint32_t settore_corrente = s_ptr / 4096;
		uint32_t settore_finale = (s_ptr + sizeof(LogRecord) - 1) / 4096;

		if ((s_ptr % 4096) == 0) {
			W25Q_EraseSector(s_ptr);
		} else if (settore_finale > settore_corrente) {
			W25Q_EraseSector(settore_finale * 4096);
		}
		// ----------------------------------

		W25Q_WritePage(s_ptr, (uint8_t*) &t, sizeof(LogRecord));
		HAL_Delay(5);

		s_ptr += sizeof(LogRecord);
		f_ptr += sizeof(LogRecord);
	}
	W25Q_RilasciaBus();
	FRAM_Write32(0x00, s_ptr);
	FRAM_Write32(0x08, LOG_START_ADDR); // Resetta FRAM
	HAL_UART_Transmit(&huart2, (uint8_t*) "[SYS] Travaso FRAM completato.\r\n",
			32, 100);
}

void W25Q_PrendiBus(void) {
	GPIO_InitTypeDef G = { 0 };
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_GPIOE_CLK_ENABLE();
	G.Pin = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
	G.Mode = GPIO_MODE_AF_PP;
	G.Alternate = GPIO_AF5_SPI1;
	G.Pull = GPIO_NOPULL;
	G.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
	HAL_GPIO_Init(GPIOA, &G);
	G.Pin = CS1_W25Q_Pin;
	G.Mode = GPIO_MODE_OUTPUT_PP;
	G.Pull = GPIO_NOPULL;
	G.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
	HAL_GPIO_Init(GPIOE, &G);
	HAL_GPIO_WritePin(GPIOE, CS1_W25Q_Pin, GPIO_PIN_SET);
	HAL_SPI_Init(&hspi1);
	HAL_Delay(1);
	HAL_GPIO_WritePin(GPIOE, CS1_W25Q_Pin, GPIO_PIN_RESET);
	uint8_t wake_cmd = 0xAB;
	HAL_SPI_Transmit(&hspi1, &wake_cmd, 1, 100);
	HAL_GPIO_WritePin(GPIOE, CS1_W25Q_Pin, GPIO_PIN_SET);
	HAL_Delay(3);
}

void W25Q_RilasciaBus(void) {
	// ---> 1. COMANDO SOFTWARE DEEP POWER-DOWN (0xB9) <---
	uint8_t sleep_cmd = 0xB9;
	HAL_GPIO_WritePin(GPIOE, CS1_W25Q_Pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(&hspi1, &sleep_cmd, 1, 100);
	HAL_GPIO_WritePin(GPIOE, CS1_W25Q_Pin, GPIO_PIN_SET);
	// Il chip entra in Deep Power-Down in circa 3 microsecondi (consumo ~1µA)

	// Spegniamo la periferica SPI per risparmiare energia nel micro
	HAL_SPI_DeInit(&hspi1);

	GPIO_InitTypeDef G = { 0 };

	// 2. Isoliamo SOLO i pin dati e clock (MISO, MOSI, SCK)
	G.Pin = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
	G.Mode = GPIO_MODE_ANALOG;
	G.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(GPIOA, &G);

	// 3. Con pull-up esterno da 10k, mettiamo anche il CS in ANALOG (alta impedenza):
		// zero consumi in STOP Mode, CS tenuto alto dai 10k e bus libero per l'ESP32.
		G.Pin = CS1_W25Q_Pin;
		G.Mode = GPIO_MODE_ANALOG;
		G.Pull = GPIO_NOPULL;
		HAL_GPIO_Init(GPIOE, &G);
}

void W25Q_WriteEnable(void) {
	uint8_t cmd = W25Q_WRITE_ENABLE;
	HAL_GPIO_WritePin(GPIOE, CS1_W25Q_Pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(&hspi1, &cmd, 1, 100);
	HAL_GPIO_WritePin(GPIOE, CS1_W25Q_Pin, GPIO_PIN_SET);
}

void W25Q_WaitForWriteEnd(void) {
	uint8_t cmd = W25Q_READ_STAT1, status = 0;
	uint32_t start = HAL_GetTick();
	HAL_GPIO_WritePin(GPIOE, CS1_W25Q_Pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(&hspi1, &cmd, 1, 100);
	do {
		HAL_SPI_Receive(&hspi1, &status, 1, 10);
		if ((HAL_GetTick() - start) > 500)
			break;
	} while ((status & 0x01) == 0x01);
	HAL_GPIO_WritePin(GPIOE, CS1_W25Q_Pin, GPIO_PIN_SET);
}

void W25Q_EraseSector(uint32_t addr) {
	W25Q_WriteEnable();
	uint8_t hdr[4] = { W25Q_SECTOR_ERASE, (addr >> 16) & 0xFF, (addr >> 8)
			& 0xFF, addr & 0xFF };
	HAL_GPIO_WritePin(GPIOE, CS1_W25Q_Pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(&hspi1, hdr, 4, 100);
	HAL_GPIO_WritePin(GPIOE, CS1_W25Q_Pin, GPIO_PIN_SET);
	W25Q_WaitForWriteEnd();
}

void W25Q_WritePage(uint32_t addr, uint8_t *data, uint16_t sz) {
	uint16_t bytes_scritto = 0;

	// Questo ciclo "affetta" il pacchetto in blocchi da 256 byte per assecondare la memoria!
	while (bytes_scritto < sz) {
		uint32_t cur_addr = addr + bytes_scritto;
		uint16_t spazio_pagina = 256 - (cur_addr % 256);
		uint16_t bytes_da_scrivere = (sz - bytes_scritto);

		if (bytes_da_scrivere > spazio_pagina) {
			bytes_da_scrivere = spazio_pagina;
		}

		W25Q_WriteEnable();
		uint8_t hdr[4] = { W25Q_PAGE_PROGRAM, (cur_addr >> 16) & 0xFF, (cur_addr >> 8) & 0xFF, cur_addr & 0xFF };
		HAL_GPIO_WritePin(GPIOE, CS1_W25Q_Pin, GPIO_PIN_RESET);
		HAL_SPI_Transmit(&hspi1, hdr, 4, 100);
		HAL_SPI_Transmit(&hspi1, data + bytes_scritto, bytes_da_scrivere, 500);
		HAL_GPIO_WritePin(GPIOE, CS1_W25Q_Pin, GPIO_PIN_SET);
		W25Q_WaitForWriteEnd();

		bytes_scritto += bytes_da_scrivere;
	}
}

void W25Q_ReadData(uint32_t addr, uint8_t *data, uint16_t sz) {
	uint8_t hdr[4] = { W25Q_READ_DATA, (addr >> 16) & 0xFF, (addr >> 8) & 0xFF,
			addr & 0xFF };
	HAL_GPIO_WritePin(GPIOE, CS1_W25Q_Pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(&hspi1, hdr, 4, 100);
	HAL_SPI_Receive(&hspi1, data, sz, 500);
	HAL_GPIO_WritePin(GPIOE, CS1_W25Q_Pin, GPIO_PIN_SET);
}

float calcolaTensioneReale(float v) {
	float t = v * 5.0f;



	return t;
}

float calcolaCorrenteReale(float v) {
	float c = v * 20.0f;



	return c;

}

float Leggi_Batteria_RTC(void) {
	ADC_ChannelConfTypeDef sConfig = { 0 };
	sConfig.Channel = ADC_CHANNEL_VBAT;
	sConfig.Rank = 1;
	sConfig.SamplingTime = ADC_SAMPLETIME_480CYCLES;
	HAL_ADC_ConfigChannel(&hadc1, &sConfig);
	HAL_ADC_Start(&hadc1);
	HAL_ADC_PollForConversion(&hadc1, 100);
	uint32_t adc_val = HAL_ADC_GetValue(&hadc1);
	HAL_ADC_Stop(&hadc1);
	return ((float) adc_val / 4095.0f) * 2.522f * 2.0f;
}

float Leggi_Batteria_Principale(void) {
	// Niente accensioni e delay qui! Il pin viene gestito a monte.

	// Legge PC4 (ADC_CHANNEL_14)
	ADC_ChannelConfTypeDef sConfig = { 0 };
	sConfig.Channel = ADC_CHANNEL_14;
	sConfig.Rank = 1;
	sConfig.SamplingTime = ADC_SAMPLETIME_480CYCLES;
	HAL_ADC_ConfigChannel(&hadc1, &sConfig);

	uint32_t adc_sum = 0;
	for (int j = 0; j < 10; j++) {
		HAL_ADC_Start(&hadc1);
		HAL_ADC_PollForConversion(&hadc1, 10);
		adc_sum += HAL_ADC_GetValue(&hadc1);
	}
	HAL_ADC_Stop(&hadc1);

	// Moltiplicatore x11 per via del partitore 100k/10k
	float v_reale = ((float)adc_sum / 10.0f / 4095.0f) * 2.522f * 11.0f;

	// Applicazione calibrazione Service (scudo anti-zero se mai calibrata)
	float gain = (sys_cfg.cal_vbat_gain > 0.01f) ? sys_cfg.cal_vbat_gain : 1.0f;
	return (v_reale * gain) + sys_cfg.cal_vbat_offset;
}

float Leggi_Batteria_Interna(void) {
	return 0.0f; // Temporaneo finché il circuito su PB1 non è saldato sul PCB

	// --- RIATTIVARE QUANDO PB1 È SALDATO ---
	/*ADC_ChannelConfTypeDef sConfig = { 0 };
	sConfig.Channel = ADC_CHANNEL_9;
	sConfig.Rank = 1;
	sConfig.SamplingTime = ADC_SAMPLETIME_480CYCLES;
	HAL_ADC_ConfigChannel(&hadc1, &sConfig);

	uint32_t adc_sum = 0;
	for (int j = 0; j < 10; j++) {
		HAL_ADC_Start(&hadc1);
		HAL_ADC_PollForConversion(&hadc1, 10);
		adc_sum += HAL_ADC_GetValue(&hadc1);
	}
	HAL_ADC_Stop(&hadc1);

	return ((float)adc_sum / 10.0f / 4095.0f) * 2.522f * 2.0f;
*/
}



void Invia_Sync_a_ESP32(void) {
	HAL_IWDG_Refresh(&hiwdg);
	static char sb[1024];
	sprintf(sb, "SYNC:INFO,%s\n", serial_number);
	HAL_UART_Transmit(&huart3, (uint8_t*) sb, strlen(sb), 100);
	HAL_Delay(15); // <--- AUMENTATO

	sprintf(sb, "SYNC:ERR,%d,%d\n", err_fram, err_spi);
	HAL_UART_Transmit(&huart3, (uint8_t*) sb, strlen(sb), 100);
	HAL_Delay(15);


	uint32_t val_log_sync = sys_cfg.intervallo_campionamento_ms / 60000;
	if (sys_cfg.intervallo_campionamento_ms == 10000) val_log_sync = 99;

	sprintf(sb, "SYNC:LOG,%lu,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n", val_log_sync, sys_cfg.modo_lavoro, sys_cfg.mnf_abilitato, sys_cfg.mnf_ora_inizio, sys_cfg.mnf_ora_fine, sys_cfg.mnf_intervallo, sys_cfg.picco_abilitato, (int) sys_cfg.picco_soglia, sys_cfg.picco_campioni, sys_cfg.canali_D[0].modo, sys_cfg.canali_D[1].modo, sys_cfg.canali_D[2].modo, sys_cfg.canali_D[3].modo, sys_cfg.canali_D[4].modo, sys_cfg.canali_D[5].modo, sys_cfg.usa_ora_locale);
	HAL_UART_Transmit(&huart3, (uint8_t*) sb, strlen(sb), 100);
	HAL_Delay(15);

	sprintf(sb, "SYNC:TX,%lu\n", sys_cfg.intervallo_invio_minuti);
	HAL_UART_Transmit(&huart3, (uint8_t*) sb, strlen(sb), 100);
	HAL_Delay(15);

	sprintf(sb, "SYNC:COM,%s,%s,%d,%s,%d,%s,%s,%s,%s,%d\n",
	        strlen(sys_cfg.apn_modem) > 0 ? sys_cfg.apn_modem : "*",
	        strlen(sys_cfg.ip_server) > 0 ? sys_cfg.ip_server : "*",
	        sys_cfg.porta_server,
	        strlen(sys_cfg.api_key) > 0 ? sys_cfg.api_key : "*",
	        sys_cfg.protocollo_invio,
	        strlen(sys_cfg.mqtt_client_id) > 0 ? sys_cfg.mqtt_client_id : "*",
	        strlen(sys_cfg.mqtt_user) > 0 ? sys_cfg.mqtt_user : "*",
	        strlen(sys_cfg.mqtt_pass) > 0 ? sys_cfg.mqtt_pass : "*",
	        strlen(sys_cfg.mqtt_topic) > 0 ? sys_cfg.mqtt_topic : "*",
	        sys_cfg.mqtt_retain); // <--- AGGIUNTO QUI ALLA FINE
	HAL_UART_Transmit(&huart3, (uint8_t*) sb, strlen(sb), 100);
	HAL_Delay(15);

	sprintf(sb, "SYNC:SRV2,%d,%s,%d,%s\n", sys_cfg.server2_en, strlen(sys_cfg.ip_server2) > 0 ? sys_cfg.ip_server2 : "*", sys_cfg.porta_server2, strlen(sys_cfg.api_key2) > 0 ? sys_cfg.api_key2 : "*");
	HAL_UART_Transmit(&huart3, (uint8_t*) sb, strlen(sb), 100);
	HAL_Delay(15);

	for (int i = 0; i < 4; i++) {
		sprintf(sb, "SYNC:CH%d,%d,%d,%.3f,%.3f,%.3f,%d\n", i + 1, sys_cfg.canali_A[i].enabled, sys_cfg.canali_A[i].tipo, sys_cfg.canali_A[i].offset, sys_cfg.canali_A[i].fondo_scala, sys_cfg.canali_A[i].offset_lettura, sys_cfg.canali_A[i].warmup_sec);
		HAL_UART_Transmit(&huart3, (uint8_t*) sb, strlen(sb), 100);
		HAL_Delay(15);
	}

	for (int i = 0; i < 6; i++) {
		sprintf(sb, "SYNC:D%d,%d,%.3f,%d,%.3f,%d,%d\n", i + 1, sys_cfg.canali_D[i].modo, sys_cfg.canali_D[i].peso_impulso, sys_cfg.canali_D[i].unita_tempo, sys_cfg.canali_D[i].molt_tot, sys_cfg.canali_D[i].pin_dir, sys_cfg.canali_D[i].logica_dir);
		HAL_UART_Transmit(&huart3, (uint8_t*) sb, strlen(sb), 100);
		HAL_Delay(15);
	}

	uint32_t pp_hi = (uint32_t)(sys_cfg.math_mask_p >> 32);
		uint32_t pp_lo = (uint32_t)(sys_cfg.math_mask_p & 0xFFFFFFFF);
		uint32_t nn_hi = (uint32_t)(sys_cfg.math_mask_n >> 32);
		uint32_t nn_lo = (uint32_t)(sys_cfg.math_mask_n & 0xFFFFFFFF);
		sprintf(sb, "SYNC:MATH,%d,%lu,%lu,%lu,%lu\n", sys_cfg.math_en, pp_hi, pp_lo, nn_hi, nn_lo);
		HAL_UART_Transmit(&huart3, (uint8_t*) sb, strlen(sb), 100);
		HAL_Delay(15);

		sprintf(sb, "SYNC:AV,%d,%d,%d,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n", sys_cfg.av_en, sys_cfg.av_profilo, sys_cfg.av_liv_src, sys_cfg.av_vel_src, sys_cfg.av_unit, sys_cfg.av_tot_unit, sys_cfg.av_dim1, sys_cfg.av_dim2, sys_cfg.av_dim3, sys_cfg.av_dim4, sys_cfg.av_sens_off, sys_cfg.av_sludge, sys_cfg.av_calib);
	HAL_UART_Transmit(&huart3, (uint8_t*) sb, strlen(sb), 100);
	HAL_Delay(15);

	sprintf(sb, "SYNC:AV_TAB");
	for (int i = 0; i < 10; i++) {
		sprintf(sb + strlen(sb), ",%.3f,%.3f", sys_cfg.av_free_h[i], sys_cfg.av_free_w[i]);
	}
	strcat(sb, "\n");
	HAL_UART_Transmit(&huart3, (uint8_t*) sb, strlen(sb), 100);
	HAL_Delay(15);

	sprintf(sb, "SYNC:MNF_CH,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d",
			sys_cfg.mnf_mask_A[0], sys_cfg.mnf_mask_A[1], sys_cfg.mnf_mask_A[2], sys_cfg.mnf_mask_A[3],
			sys_cfg.mnf_mask_D[0], sys_cfg.mnf_mask_D[1], sys_cfg.mnf_mask_D[2], sys_cfg.mnf_mask_D[3], sys_cfg.mnf_mask_D[4], sys_cfg.mnf_mask_D[5],
			sys_cfg.mnf_mask_math);
	for (int i = 0; i < 32; i++) {
		sprintf(sb + strlen(sb), ",%d", sys_cfg.mnf_mask_M[i]);
	}
	strcat(sb, "\n");
	HAL_UART_Transmit(&huart3, (uint8_t*) sb, strlen(sb), 100);
	HAL_Delay(15);

	RTC_DateTypeDef sDate = {0};
		RTC_TimeTypeDef sTime = {0};
	HAL_RTC_GetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
	HAL_RTC_GetDate(&hrtc, &sDate, RTC_FORMAT_BIN);
	if (sDate.Year < 24) {
		HAL_UART_Transmit(&huart3, (uint8_t*) "VAL:TIME,ERROR\n", 15, 100);
	} else {
		sprintf(sb, "VAL:TIME,20%02d/%02d/%02d %02d:%02d:%02d\n", sDate.Year, sDate.Month, sDate.Date, sTime.Hours, sTime.Minutes, sTime.Seconds);
		HAL_UART_Transmit(&huart3, (uint8_t*) sb, strlen(sb), 100);
	}
	HAL_Delay(15);

	sprintf(sb, "VAL:VRTC,%.2f\n", Leggi_Batteria_RTC());
	HAL_UART_Transmit(&huart3, (uint8_t*) sb, strlen(sb), 100);
	HAL_Delay(15);

	sprintf(sb, "SYNC:MB,%lu,%d,%d,%u,%u\n", sys_cfg.mb_baudrate, sys_cfg.mb_parity, sys_cfg.mb_stopbits, sys_cfg.mb_timeout_ms, sys_cfg.mb_warmup_sec);
		HAL_UART_Transmit(&huart3, (uint8_t*) sb, strlen(sb), 100);
		HAL_Delay(15);

		// ---> INIZIO INSERIMENTO: SINCRONIZZAZIONE CALIBRAZIONI AL BOOT <---
			sprintf(sb, "SYNC:CAL,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
					sys_cfg.cal_offset[0], sys_cfg.cal_gain[0],
					sys_cfg.cal_offset[1], sys_cfg.cal_gain[1],
					sys_cfg.cal_offset[2], sys_cfg.cal_gain[2],
					sys_cfg.cal_offset[3], sys_cfg.cal_gain[3],
					sys_cfg.cal_vbat_offset, sys_cfg.cal_vbat_gain);
			HAL_UART_Transmit(&huart3, (uint8_t*) sb, strlen(sb), 100);
			HAL_Delay(15);
			// ---> FINE INSERIMENTO <---

	sprintf(sb, "SYNC:TRACE,%d\n", sys_cfg.trace_mode);
	HAL_UART_Transmit(&huart3, (uint8_t*) sb, strlen(sb), 100);
	HAL_Delay(15);

	for (int i = 0; i < 32; i++) {
		sprintf(sb, "SYNC:SM%d,%d,%d,%d,%d,%d,%d,%.3f,%.3f\n", i + 1, sys_cfg.canali_M[i].enabled, sys_cfg.canali_M[i].slave_id, sys_cfg.canali_M[i].funzione, sys_cfg.canali_M[i].registro, sys_cfg.canali_M[i].tipo_dato, sys_cfg.canali_M[i].plc_format, sys_cfg.canali_M[i].moltiplicatore, sys_cfg.canali_M[i].offset);
		HAL_UART_Transmit(&huart3, (uint8_t*) sb, strlen(sb), 100);
		HAL_Delay(15);
		HAL_IWDG_Refresh(&hiwdg);
	}

	sprintf(sb, "SYNC:OUT,%d,%d,%d,%d,%d,%d\n", sys_cfg.out_mirror[0], sys_cfg.out_mirror[1], sys_cfg.out_mirror[2], sys_cfg.out_mirror[3], sys_cfg.out_mirror[4], sys_cfg.out_mirror[5]);
	HAL_UART_Transmit(&huart3, (uint8_t*) sb, strlen(sb), 100);
	HAL_Delay(15);

	sprintf(sb, "SYNC:MBS,%d,%d,%lu,%d,%d\n", sys_cfg.mbs_en, sys_cfg.mbs_id, sys_cfg.mbs_baud, sys_cfg.mbs_par, sys_cfg.mbs_stop);
	HAL_UART_Transmit(&huart3, (uint8_t*) sb, strlen(sb), 100);
	HAL_Delay(15);

	// --- NUOVO: INVIO STATO MEMORIA FLASH (Puntatori di Scrittura e Lettura) ---
		uint32_t ptr_w = FRAM_Read32(0x00);
		uint32_t ptr_r = FRAM_Read32(0x10);
		uint32_t wrap_flag = FRAM_Read32(0x0C);
		sprintf(sb, "SYNC:MEM,%lu,%lu,%lu\n", ptr_w, ptr_r, wrap_flag);
		HAL_UART_Transmit(&huart3, (uint8_t*) sb, strlen(sb), 100);
		HAL_Delay(15);
		// -------------------------------------------------------------------------

	sys_cfg.al_testo[0][39] = '\0'; sys_cfg.al_testo[1][39] = '\0'; sys_cfg.al_testo[2][39] = '\0';
	static char t1_s[40], t2_s[40], t3_s[40];
	strcpy(t1_s, strlen(sys_cfg.al_testo[0]) > 0 ? sys_cfg.al_testo[0] : "*");
	strcpy(t2_s, strlen(sys_cfg.al_testo[1]) > 0 ? sys_cfg.al_testo[1] : "*");
	strcpy(t3_s, strlen(sys_cfg.al_testo[2]) > 0 ? sys_cfg.al_testo[2] : "*");
	char n1_s[16], n2_s[16], n3_s[16];
	strcpy(n1_s, strlen(sys_cfg.telefono_1) > 0 ? sys_cfg.telefono_1 : "*");
	strcpy(n2_s, strlen(sys_cfg.telefono_2) > 0 ? sys_cfg.telefono_2 : "*");
	strcpy(n3_s, strlen(sys_cfg.telefono_3) > 0 ? sys_cfg.telefono_3 : "*");

	sprintf(sb, "SYNC:ALM,%d,%d,%s,%s,%s,%d,%d,%.2f,%d,%d,%s,%d,%d,%.2f,%d,%d,%s,%d,%d,%.2f,%d,%d,%s\n",
	    sys_cfg.abilita_sms, sys_cfg.sms_max_giorno, n1_s, n2_s, n3_s,
	    sys_cfg.al_ch[0], sys_cfg.al_segno[0], sys_cfg.al_valore[0], sys_cfg.al_campioni_on[0], sys_cfg.al_campioni_off[0], t1_s,
	    sys_cfg.al_ch[1], sys_cfg.al_segno[1], sys_cfg.al_valore[1], sys_cfg.al_campioni_on[1], sys_cfg.al_campioni_off[1], t2_s,
	    sys_cfg.al_ch[2], sys_cfg.al_segno[2], sys_cfg.al_valore[2], sys_cfg.al_campioni_on[2], sys_cfg.al_campioni_off[2], t3_s);
	HAL_UART_Transmit(&huart3, (uint8_t*) sb, strlen(sb), 100);
}

void Genera_Stringa_Configurazione(char *payload) {
	char buffer[1024];

	sprintf(payload,
			"\"fw_stm\":{\"value\":%.1f},\"fw_esp\":{\"value\":%.1f},\"intervallo_invio_dati\":{\"value\":%lu},\"minuti_campionamento\":{\"value\":%lu},\"modo_lavoro\":{\"value\":%d}",
			FW_VER_STM,
			FW_VER_ESP,
			sys_cfg.intervallo_invio_minuti,
			sys_cfg.intervallo_campionamento_ms / 60000,
			sys_cfg.modo_lavoro);


	for (int i = 0; i < 4; i++) {
		if (sys_cfg.canali_A[i].enabled) {
			sprintf(buffer,
					",\"inizio_scala_ai%d\":{\"value\":%.3f},\"fondo_scala_ai%d\":{\"value\":%.3f},\"offset_ai%d\":{\"value\":%.3f},\"tipo_analogico_ai%d\":{\"value\":%d},\"warmup_ai%d\":{\"value\":%d}",
					i + 1, sys_cfg.canali_A[i].offset, i + 1,
					sys_cfg.canali_A[i].fondo_scala, i + 1,
					sys_cfg.canali_A[i].offset_lettura, i + 1,
					sys_cfg.canali_A[i].tipo, i + 1,
					sys_cfg.canali_A[i].warmup_sec);
			strcat(payload, buffer);
		}
	}

	for (int i = 0; i < 6; i++) {
		if (sys_cfg.canali_D[i].modo > 0) {
			sprintf(buffer, ",\"modo_digitale_di%d\":{\"value\":%d}", i + 1,
					sys_cfg.canali_D[i].modo);
			strcat(payload, buffer);
			if (sys_cfg.canali_D[i].modo == 1) {
				sprintf(buffer,
						",\"peso_impulso_di%d\":{\"value\":%.3f},\"unita_tempo_di%d\":{\"value\":%d},\"moltip_tot_di%d\":{\"value\":%.3f}",
						i + 1, sys_cfg.canali_D[i].peso_impulso, i + 1,
						sys_cfg.canali_D[i].unita_tempo, i + 1,
						sys_cfg.canali_D[i].molt_tot);
				strcat(payload, buffer);
			}
		}
	}

	uint8_t mb_attivo = 0;
	for (int i = 0; i < 32; i++) {
		if (sys_cfg.canali_M[i].enabled) {
			mb_attivo = 1;
			sprintf(buffer,
					",\"nodo_%d_moltiplicatore\":{\"value\":%.3f},\"nodo_%d_offset\":{\"value\":%.3f}",
					i + 1, sys_cfg.canali_M[i].moltiplicatore, i + 1,
					sys_cfg.canali_M[i].offset);
			strcat(payload, buffer);
		}
	}
	if (mb_attivo) {
		sprintf(buffer, ",\"mb_warmup_sec\":{\"value\":%u}", sys_cfg.mb_warmup_sec);
		strcat(payload, buffer);
	}

	if (sys_cfg.mnf_abilitato == 1) {
		sprintf(buffer, ",\"mnf_ora_inizio\":{\"value\":%d},\"mnf_ora_fine\":{\"value\":%d}",
				sys_cfg.mnf_ora_inizio, sys_cfg.mnf_ora_fine);
		strcat(payload, buffer);
	}

	if (sys_cfg.av_en > 0) {
		sprintf(buffer,
				",\"av_en\":{\"value\":%d},\"av_prof\":{\"value\":%d},\"av_src_liv\":{\"value\":%d},\"av_src_vel\":{\"value\":%d},\"av_unit\":{\"value\":%d},\"av_dim1\":{\"value\":%.3f},\"av_dim2\":{\"value\":%.3f},\"av_dim3\":{\"value\":%.3f},\"av_sens_off\":{\"value\":%.3f},\"av_fango\":{\"value\":%.3f},\"av_calib\":{\"value\":%.3f}",
				sys_cfg.av_en, sys_cfg.av_profilo, sys_cfg.av_liv_src,
				sys_cfg.av_vel_src, sys_cfg.av_unit, sys_cfg.av_dim1,
				sys_cfg.av_dim2, sys_cfg.av_dim3, sys_cfg.av_sens_off,
				sys_cfg.av_sludge, sys_cfg.av_calib);
		strcat(payload, buffer);
	}
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
	__disable_irq();
	// Se si blocca qui, te lo dice!
	HAL_UART_Transmit(&huart2,
			(uint8_t*) "\r\n[SYS] ERRORE CRITICO HARDWARE (Error_Handler)!\r\n",
			50, 1000);
	while (1) {
	}
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
