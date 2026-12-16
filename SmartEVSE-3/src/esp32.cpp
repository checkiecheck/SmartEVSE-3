#include <unordered_map>
#if MODEM
#include <stdint.h>
#include <stdio.h>
int8_t InitialSoC = -1;                                                     // State of charge of car
int8_t FullSoC = -1;                                                        // SoC car considers itself fully charged
int8_t ComputedSoC = -1;                                                    // Estimated SoC, based on charged kWh
int8_t RemainingSoC = -1;                                                   // Remaining SoC, based on ComputedSoC
int32_t TimeUntilFull = -1;                                                 // Remaining time until car reaches FullSoC, in seconds
int32_t EnergyCapacity = -1;                                                // Car's total battery capacity
int32_t EnergyRequest = -1;                                                 // Requested amount of energy by car
char EVCCID[32];                                                            // Car's EVCCID (EV Communication Controller Identifer)
char RequiredEVCCID[32] = "";                                               // Required EVCCID before allowing charging
#endif


#include <ArduinoJson.h>
#include <SPI.h>
#include <Preferences.h>

#include <FS.h>
#include <LittleFS.h>

#include <WiFi.h>
#include "network_common.h"
#include "esp_ota_ops.h"
#include "mbedtls/md_internal.h"

#include <HTTPClient.h>
#include <ESPmDNS.h>
#include <Update.h>
#include <glcd.h>

#include <Logging.h>
#include <ModbusServerRTU.h>        // Slave/node
#include <ModbusClientRTU.h>        // Master
#include <time.h>

#include <soc/sens_reg.h>
#include <soc/sens_struct.h>
#include <driver/adc.h>
#include <esp_adc_cal.h>
#include <soc/rtc_io_struct.h>

#include "esp32.h"
#include "glcd.h"
#include "utils.h"
#include "OneWire.h"
#include "OneWireESP32.h"
#include "modbus.h"
#include "meter.h"
#include "webhook.h"

//OCPP includes
#include <MicroOcpp.h>
#include <MicroOcppMongooseClient.h>
#include <MicroOcpp/Core/Configuration.h>
#include <MicroOcpp/Core/Context.h>
#include <MicroOcpp/Model/FirmwareManagement/FirmwareService.h>


// Create a ModbusRTU server, client and bridge instance on Serial1
ModbusServerRTU MBserver(2000, PIN_RS485_DIR);     // TCP timeout set to 2000 ms
ModbusClientRTU MBclient(PIN_RS485_DIR);
static esp_adc_cal_characteristics_t * adc_chars_PP;
static esp_adc_cal_characteristics_t * adc_chars_Temperature;
extern ModbusMessage MBEVMeterResponse(ModbusMessage request);

hw_timer_t * timerA = NULL;
Preferences preferences;


// Macros to only write if value changed
// Note: arguments cannot have side effects (eg. i++) since they are evaluated multiple times
// Also when called after an else, wrap it in {}
ShadowPreferences shadowPrefs;

#define PREFS_PUT_UCHAR_IF_CHANGED(key, var)  shadowPrefs.markUChar (key, &(var))
#define PREFS_PUT_USHORT_IF_CHANGED(key, var) shadowPrefs.markUShort(key, &(var))
#define PREFS_PUT_ULONG_IF_CHANGED(key, var)  shadowPrefs.markULong (key, &(var))
#define PREFS_PUT_BOOL_IF_CHANGED(key, var)   shadowPrefs.markBool  (key, &(var))
#define PREFS_PUT_STRING_IF_CHANGED(key, var) shadowPrefs.markString(key, &(var))

uint16_t LCDPin = 0;                                                        // PINcode to operate LCD keys from web-interface
uint8_t PIN_SW_IN, PIN_ACTA, PIN_ACTB, PIN_RCM_FAULT, PIN_RS485_RX; //these pins have to be assigned dynamically because of hw version v3.1

extern esp_adc_cal_characteristics_t * adc_chars_CP;
extern void setStatePowerUnavailable(void);
extern char IsCurrentAvailable(void);
extern uint8_t Force_Single_Phase_Charging(void);
extern unsigned char RFID[8];
extern uint8_t pilot;

extern const char StrStateName[15][13];
const char StrStateNameWeb[15][17] = {"Ready to Charge", "Connected to EV", "Charging", "D", "Request State B", "State B OK", "Request State C", "State C OK", "Activate", "Charging Stopped", "Stop Charging", "Modem Setup", "Modem Request", "Modem Done", "Modem Denied"};
const char StrErrorNameWeb[9][20] = {"None", "No Power Available", "Communication Error", "Temperature High", "EV Meter Comm Error", "RCM Tripped", "RCM Test", "Test IO", "Flash Error"};
const char StrMode[3][8] = {"Normal", "Smart", "Solar"};
const char StrRFIDStatusWeb[8][20] = {"Ready to read card","Present", "Card Stored", "Card Deleted", "Card already stored", "Card not in storage", "Card Storage full", "Invalid" };
extern const char StrRFIDReader[7][10] = {"Disabled", "EnableAll", "EnableOne", "Learn", "Delete", "DeleteAll", "Rmt/OCPP"};
bool BuzzerPresent = false;

// The following data will be updated by eeprom/storage data at powerup:
extern uint16_t MaxMains;
extern uint16_t MaxSumMains;
                                                                            // see https://github.com/serkri/SmartEVSE-3/issues/215
                                                                            // 0 means disabled, allowed value 10 - 600 A
extern uint8_t MaxSumMainsTime;
extern uint16_t MaxSumMainsTimer;
extern uint16_t GridRelayMaxSumMains;
                                                                            // Meant to obey par 14a of Energy Industry Act, where the provider can switch a device
                                                                            // down to 4.2kW by a relay connected to the "switch" connectors.
                                                                            // you will have to set the "Switch" setting to "GridRelay",
                                                                            // and connect the relay to the switch terminals
                                                                            // When the relay opens its contacts, power will be reduced to 4.2kW
                                                                            // The relay is only allowed on the Master
extern bool CustomButton;
extern uint16_t MaxCurrent;
extern uint16_t MinCurrent;
extern uint8_t Mode;
extern uint32_t CurrentPWM;
extern void SetCurrent(uint16_t current);

extern bool CPDutyOverride;
extern uint8_t Lock;
extern uint16_t MaxCircuit;
extern uint8_t Config;
extern uint8_t Switch;
                                                                            // 3:Smart-Solar B / 4:Smart-Solar S / 5: Grid Relay
                                                                            // 6:Custom B / 7:Custom S)
                                                                            // B=momentary push <B>utton, S=toggle <S>witch
extern uint8_t RCmon;
extern uint8_t AutoUpdate;
extern uint16_t StartCurrent;
extern uint16_t StopTime;
extern uint16_t ImportCurrent;
extern struct DelayedTimeStruct DelayedStopTime;
extern uint8_t DelayedRepeat;
extern uint8_t LCDlock;
extern uint8_t Lock;
extern uint8_t CableLock;
extern EnableC2_t EnableC2;
extern uint8_t RFIDReader;

extern uint16_t maxTemp;

extern uint16_t MaxCapacity;                                                       // Cable limit (A) (limited by the wire in the charge cable, set automatically, or manually if Config=Fixed Cable)
extern uint16_t ChargeCurrent;                                                     // Calculated Charge Current (Amps *10)
extern uint16_t OverrideCurrent;

// Load Balance variables
extern int16_t IsetBalanced;
extern uint16_t Balanced[NR_EVSES];
extern uint16_t BalancedMax[NR_EVSES];
extern uint8_t BalancedState[NR_EVSES];
extern uint16_t BalancedError[NR_EVSES];

extern Node_t Node[NR_EVSES];
extern uint16_t BacklightTimer;
extern uint8_t BacklightSet;
extern int8_t TempEVSE;
String PairingPin = "";
SemaphoreHandle_t buttonMutex = xSemaphoreCreateMutex();
uint8_t ButtonStateOverride = 0x07;                                         // Possibility to override the buttons via API
uint32_t LastBtnOverrideTime = 0;                                           // Avoid UI buttons getting stuck
bool LCDPasswordOK = false;                                                 // LCD web control PIN verification state
extern uint8_t ChargeDelay;
extern uint8_t NoCurrent;
extern uint16_t CardOffset;

extern uint8_t ConfigChanged;

extern uint16_t SolarStopTimer;
extern uint8_t State;
extern uint8_t ErrorFlags;
extern uint8_t LoadBl;
extern AccessStatus_t AccessStatus;
extern uint8_t Nr_Of_Phases_Charging;

extern uint8_t ActivationMode, ActivationTimer;                             // ActivationMode 255=inactive, x = nr of seconds we wait from B->C to go into ActivationMode
                                                                            // ActivationTimer: nr of seconds we activate
extern volatile uint16_t adcsample;
extern volatile uint16_t ADCsamples[25];                                           // declared volatile, as they are used in a ISR
extern volatile uint8_t sampleidx;
extern char str[20];

extern int phasesLastUpdate;
extern bool phasesLastUpdateFlag;
extern int16_t IrmsOriginal[3];
extern int16_t homeBatteryCurrent;
extern time_t homeBatteryLastUpdate;
// set by EXTERNAL logic through MQTT/REST to indicate cheap tariffs ahead until unix time indicated
extern uint8_t ColorOff[3] ;
extern uint8_t ColorNormal[3] ;
extern uint8_t ColorSmart[3] ;
extern uint8_t ColorSolar[3] ;
extern uint8_t ColorCustom[3];

#define FW_UPDATE_DELAY 3600                                                    // time between detection of new version and actual update in seconds
extern uint16_t firmwareUpdateTimer;
                                                                                // 0 means timer inactive
                                                                                // 0 < timer < FW_UPDATE_DELAY means we are in countdown for an actual update
                                                                                // FW_UPDATE_DELAY <= timer <= 0xffff means we are in countdown for checking
                                                                                //                                              whether an update is necessary
extern OneWire32& ds();
extern CapacityNode* first_interval;

uint8_t OcppMode = OCPP_MODE; //OCPP Client mode. 0:Disable / 1:Enable

unsigned char OcppRfidUuid [7];
size_t OcppRfidUuidLen;
unsigned long OcppLastRfidUpdate;
unsigned long OcppTrackLastRfidUpdate;

bool OcppForcesLock = false;
std::shared_ptr<MicroOcpp::Configuration> OcppUnlockConnectorOnEVSideDisconnect; // OCPP Config for RFID-based transactions: if false, demand same RFID card again to unlock connector
std::shared_ptr<MicroOcpp::Transaction> OcppLockingTx; // Transaction which locks connector until same RFID card is presented again

bool OcppTrackPermitsCharge = false;
bool OcppTrackAccessBit = false;
uint8_t OcppTrackCPvoltage = PILOT_NOK; //track positive part of CP signal for OCPP transaction logic
MicroOcpp::MOcppMongooseClient *OcppWsClient;

float OcppCurrentLimit = -1.f; // Negative value: no OCPP limit defined

unsigned long OcppStopReadingSyncTime; // Stop value synchronization: delay StopTransaction by a few seconds so it reports an accurate energy reading

bool OcppDefinedTxNotification;
MicroOcpp::TxNotification OcppTrackTxNotification;
unsigned long OcppLastTxNotification;

unsigned long OcppLastOcppResponse = 0; // Timestamp of last OCPP-level response (not WS pings)


// Some low level stuff here to setup the ADC, and perform the conversion.
//
//
uint16_t IRAM_ATTR local_adc1_read(int channel) {
    uint16_t adc_value;

    SENS.sar_read_ctrl.sar1_dig_force = 0;                      // switch SARADC into RTC channel 
    SENS.sar_meas_wait2.force_xpd_sar = SENS_FORCE_XPD_SAR_PU;  // adc_power_on
    RTCIO.hall_sens.xpd_hall = false;                           // disable other peripherals
    
    //adc_ll_amp_disable()  // Close ADC AMP module if don't use it for power save.
    SENS.sar_meas_wait2.force_xpd_amp = SENS_FORCE_XPD_AMP_PD;  // channel is set in the convert function
    // disable FSM, it's only used by the LNA.
    SENS.sar_meas_ctrl.amp_rst_fb_fsm = 0; 
    SENS.sar_meas_ctrl.amp_short_ref_fsm = 0;
    SENS.sar_meas_ctrl.amp_short_ref_gnd_fsm = 0;
    SENS.sar_meas_wait1.sar_amp_wait1 = 1;
    SENS.sar_meas_wait1.sar_amp_wait2 = 1;
    SENS.sar_meas_wait2.sar_amp_wait3 = 1; 

    // adc_hal_set_controller(ADC_NUM_1, ADC_CTRL_RTC);         //Set controller
    // see esp-idf/components/hal/esp32/include/hal/adc_ll.h
    SENS.sar_read_ctrl.sar1_dig_force       = 0;                // 1: Select digital control;       0: Select RTC control.
    SENS.sar_meas_start1.meas1_start_force  = 1;                // 1: SW control RTC ADC start;     0: ULP control RTC ADC start.
    SENS.sar_meas_start1.sar1_en_pad_force  = 1;                // 1: SW control RTC ADC bit map;   0: ULP control RTC ADC bit map;
    SENS.sar_touch_ctrl1.xpd_hall_force     = 1;                // 1: SW control HALL power;        0: ULP FSM control HALL power.
    SENS.sar_touch_ctrl1.hall_phase_force   = 1;                // 1: SW control HALL phase;        0: ULP FSM control HALL phase.

    // adc_hal_convert(ADC_NUM_1, channel, &adc_value);
    // see esp-idf/components/hal/esp32/include/hal/adc_ll.h
    SENS.sar_meas_start1.sar1_en_pad = (1 << channel);          // select ADC channel to sample on
    while (SENS.sar_slave_addr1.meas_status != 0);              // wait for conversion to be idle (blocking)
    SENS.sar_meas_start1.meas1_start_sar = 0;         
    SENS.sar_meas_start1.meas1_start_sar = 1;                   // start ADC conversion
    while (SENS.sar_meas_start1.meas1_done_sar == 0);           // wait (blocking) for conversion to finish
    adc_value = SENS.sar_meas_start1.meas1_data_sar;            // read ADC value from register

    return adc_value;
}



// CP pin low to high transition ISR
//
//
void IRAM_ATTR onCPpulse() {

  // reset timer, these functions are in IRAM !
  timerWrite(timerA, 0);                                        
  timerAlarmEnable(timerA);
}



// Timer interrupt handler
// in STATE A this is called every 1ms (autoreload)
// in STATE B/C there is a PWM signal, and the Alarm is set to 5% after the low-> high transition of the PWM signal
void IRAM_ATTR onTimerA() {

  RTC_ENTER_CRITICAL();
  adcsample = local_adc1_read(ADC1_CHANNEL_3);

  RTC_EXIT_CRITICAL();

  ADCsamples[sampleidx++] = adcsample;
  if (sampleidx == 25) sampleidx = 0;
}


// --------------------------- END of ISR's -----------------------------------------------------

// Inverse function of SetCurrent (for monitoring and debugging purposes); used by OCPP
uint16_t GetCurrent() {
    uint32_t DutyCycle = CurrentPWM;

    if (DutyCycle < 102) {
        return 0; //PWM off or ISO15118 modem enabled
    } else if (DutyCycle < 870) {
        return (DutyCycle * 1000 / 1024) * 0.6 + 1; // invert duty cycle formula + fixed rounding error correction
    } else if (DutyCycle <= 983) {
        return ((DutyCycle * 1000 / 1024)- 640) * 2.5 + 3; // invert duty cycle formula + fixed rounding error correction
    } else {
        return 0; //constant +12V
    }
}


// Sample the Temperature sensor.
//
int8_t TemperatureSensor() {
    uint32_t sample, voltage;
    signed char Temperature;

    RTC_ENTER_CRITICAL();
    // Sample Temperature Sensor
    sample = local_adc1_read(ADC1_CHANNEL_0);
    RTC_EXIT_CRITICAL();

    // voltage range is from 0-2200mV 
    voltage = esp_adc_cal_raw_to_voltage(sample, adc_chars_Temperature);

    // The MCP9700A temperature sensor outputs 500mV at 0C, and has a 10mV/C change in output voltage.
    // so 750mV is 25C, 400mV = -10C
    Temperature = (signed int)(voltage - 500)/10;
    //_LOG_A("\nTemp: %i C (%u mV) ", Temperature , voltage);
    
    return Temperature;
}

// Sample the Proximity Pin, and determine the maximum current the cable can handle.
//
uint8_t ProximityPin() {
    uint32_t sample, voltage;
    uint8_t MaxCap = 13;                                               // No resistor, Max cable current = 13A

    RTC_ENTER_CRITICAL();
    // Sample Proximity Pilot (PP)
    sample = local_adc1_read(ADC1_CHANNEL_6);
    RTC_EXIT_CRITICAL();

    voltage = esp_adc_cal_raw_to_voltage(sample, adc_chars_PP);

    if (!Config) {                                                          // Configuration (0:Socket / 1:Fixed Cable)
        //socket
        _LOG_A("PP pin: %u (%u mV)\n", sample, voltage);
    } else {
        //fixed cable
        _LOG_A("PP pin: %u (%u mV) (warning: fixed cable configured so PP probably disconnected, making this reading void)\n", sample, voltage);
    }

    if ((voltage > 1200) && (voltage < 1400)) MaxCap = 16;             // Max cable current = 16A	680R -> should be around 1.3V
    if ((voltage > 500) && (voltage < 700)) MaxCap = 32;               // Max cable current = 32A	220R -> should be around 0.6V
    if ((voltage > 200) && (voltage < 400)) MaxCap = 63;               // Max cable current = 63A	100R -> should be around 0.3V

    if (Config) MaxCap = MaxCurrent;                                   // Override with MaxCurrent when Fixed Cable is used.
    return MaxCap;
}


/**
 * Get name of a state
 *
 * @param uint8_t State
 * @return uint8_t[] Name
 */
const char * getStateName(uint8_t StateCode) {
    if(StateCode < 15) return StrStateName[StateCode];
    else return "NOSTATE";
}


const char * getStateNameWeb(uint8_t StateCode) {
    if(StateCode < 15) return StrStateNameWeb[StateCode];
    else return "NOSTATE";    
}


uint8_t getErrorId(uint8_t ErrorCode) {
    uint8_t count = 0;
    //find the error bit that is set
    while (ErrorCode) {
        count++;
        ErrorCode = ErrorCode >> 1;
    }    
    return count;
}


const char * getErrorNameWeb(uint8_t ErrorCode) {
    uint8_t count = 0;
    count = getErrorId(ErrorCode);
    if(count < 9) return StrErrorNameWeb[count];
    else return "Multiple Errors";
}


void setLCDbacklight(uint8_t pwm) {
    if (EthPresent) {
        etherlcd_set_backlight(pwm);
    } else {
        ledcWrite(LCD_CHANNEL, pwm);
    }
}


void getButtonState() {
    // Sample the three < o > buttons.
    // As the buttons are shared with the SPI lines going to the LCD,
    // we have to make sure that this does not interfere by write actions to the LCD.
    // Therefore updating the LCD is also done in this task.
    xSemaphoreTake(buttonMutex, portMAX_DELAY);
    if (ButtonStateOverride != 7 && millis() - LastBtnOverrideTime < 4000)
        ButtonState = ButtonStateOverride;
    else {
        if (EthPresent) {
            // Buttons are read from CH32V003 via SPI register
            ButtonState = etherlcd_read_buttons() & 0x07;
        } else {
            pinMatrixOutDetach(PIN_LCD_SDO_B3, false, false);       // disconnect MOSI pin
            pinMode(PIN_LCD_SDO_B3, INPUT);
            pinMode(PIN_LCD_A0_B2, INPUT);

            // sample buttons                                                         < o >
            ButtonState = (digitalRead(PIN_LCD_SDO_B3) ? 4 : 0) |  // > (right)
                          (digitalRead(PIN_LCD_A0_B2)  ? 2 : 0) |  // o (middle)
                          (digitalRead(PIN_IO0_B1)     ? 1 : 0);   // < (left)

            pinMode(PIN_LCD_SDO_B3, OUTPUT);
            pinMatrixOutAttach(PIN_LCD_SDO_B3, VSPID_IN_IDX, false, false); // re-attach MOSI pin
            pinMode(PIN_LCD_A0_B2, OUTPUT);                        // switch pin back to output
        }
    }
    xSemaphoreGive(buttonMutex);
}


String readMqttCaCert() {
    if (!LittleFS.exists("/mqtt_ca.pem")) {
        _LOG_A("No /mqtt_ca.pem found.\n");
        return "";
    }
    File file = LittleFS.open("/mqtt_ca.pem", "r");
    if (!file) {
        _LOG_A("Failed to open /mqtt_ca.pem for reading.\n");
        return "";
    }
    String cert = file.readString();
    file.close();
    return cert;
}

void writeMqttCaCert(const String& cert) {
    if (cert.isEmpty()) {
        LittleFS.remove("/mqtt_ca.pem");
        _LOG_D("Removed /mqtt_ca.pem.\n");
        return;
    }
    File file = LittleFS.open("/mqtt_ca.pem", "w");
    if (!file) {
        _LOG_A("Failed to open /mqtt_ca.pem for writing.\n");
        return;
    }
    file.print(cert);
    file.close();
    _LOG_D("Wrote %d bytes to /mqtt_ca.pem.\n", cert.length());
}

#if MQTT
void mqtt_receive_callback(const String topic, const String payload) {
    if (topic == MQTTprefix + "/Set/Mode") {
        if (payload == "Off") {
            setAccess(OFF);
        } else if (payload == "Normal") {
            setMode(MODE_NORMAL);
        } else if (payload == "Solar") {
            setOverrideCurrent(0);
            setMode(MODE_SOLAR);
        } else if (payload == "Smart") {
            setMode(MODE_SMART);
        } else if (payload == "Pause") {
            setAccess(PAUSE);
        }
    } else if (topic == MQTTprefix + "/Set/CustomButton") {
        if (payload == "On") {
            CustomButton = true;
        } else {
            CustomButton = false;
        }
    } else if (topic == MQTTprefix + "/Set/CurrentOverride") {
        uint16_t RequestedCurrent = payload.toInt();
        if (RequestedCurrent == 0) {
            setOverrideCurrent(0);
        } else if (LoadBl < 2 && (Mode == MODE_NORMAL || Mode == MODE_SMART)) { // OverrideCurrent not possible on Slave
            if (RequestedCurrent >= (MinCurrent * 10) && RequestedCurrent <= (MaxCurrent * 10)) {
                setOverrideCurrent(RequestedCurrent);
            }
        }
    } else if (topic == MQTTprefix + "/Set/CurrentMaxSumMains" && LoadBl < 2) {
        uint16_t RequestedCurrent = payload.toInt();
        if (RequestedCurrent == 0) {
            MaxSumMains = 0;
        } else if (RequestedCurrent == 0 || (RequestedCurrent >= 10 && RequestedCurrent <= 600)) {
                MaxSumMains = RequestedCurrent;
        }
    } else if (topic == MQTTprefix + "/Set/CPPWMOverride") {
        int pwm = payload.toInt();
        if (pwm == -1) {
            SetCPDuty(1024);
            PILOT_CONNECTED;
            CPDutyOverride = false;
        } else if (pwm == 0) {
            SetCPDuty(0);
            PILOT_DISCONNECTED;
            CPDutyOverride = true;
        } else if (pwm <= 1024) {
            SetCPDuty(pwm);
            PILOT_CONNECTED;
            CPDutyOverride = true;
        }
    } else if (topic == MQTTprefix + "/Set/MainsMeter") {
        if (MainsMeter.Type != EM_API || LoadBl >= 2)
            return;

        int32_t L1, L2, L3, W, WH;
        int n = sscanf(payload.c_str(), "%d:%d:%d:%d:%d", &L1, &L2, &L3, &W, &WH);

        // MainsMeter can measure -200A to +200A per phase
        if ((n == 3 || n == 5) && (L1 > -2000 && L1 < 2000) && (L2 > -2000 && L2 < 2000) && (L3 > -2000 && L3 < 2000)) {
            // We expect 5 values (and accept -1 for unknown values)
            if (LoadBl < 2) {
                MainsMeter.setTimeout(COMM_TIMEOUT);
                MainsMeter.Irms[0] = L1;
                MainsMeter.Irms[1] = L2;
                MainsMeter.Irms[2] = L3;
                CalcIsum();
            }
            if (n == 5) {
                if (W > -1) {
                    // Power measurement
                    MainsMeter.PowerMeasured = W;
                }

                if (WH > -1) {
                    MainsMeter.Import_active_energy = WH;
                    MainsMeter.Export_active_energy = 0;
                    MainsMeter.UpdateEnergies();
                    MainsMeter.UpdateCapacity();
                    MainsMeter.UpdatePower();
                }
            }
        }
    } else if (topic == MQTTprefix + "/Set/EVMeter") {
        if (EVMeter.Type != EM_API)
            return;

        int32_t L1, L2, L3, W, WH;
        int n = sscanf(payload.c_str(), "%d:%d:%d:%d:%d", &L1, &L2, &L3, &W, &WH);

        // We expect 5 values (and accept -1 for unknown values)
        if (n == 5) {
            if ((L1 > -1 && L1 < 1000) && (L2 > -1 && L2 < 1000) && (L3 > -1 && L3 < 1000)) {
                // RMS currents
                EVMeter.Irms[0] = L1;
                EVMeter.Irms[1] = L2;
                EVMeter.Irms[2] = L3;
                EVMeter.CalcImeasured();
                EVMeter.Timeout = COMM_EVTIMEOUT;
            }

            if (W > -1) {
                // Power measurement
                EVMeter.PowerMeasured = W;
            }

            if (WH > -1) {
                EVMeter.Import_active_energy = WH;
                EVMeter.Export_active_energy = 0;
                EVMeter.UpdateEnergies();
            }
        }
    } else if (topic == MQTTprefix + "/Set/CircuitMeter") {
        if (CircuitMeter.Type != EM_API)
            return;

        int32_t L1, L2, L3;
        int n = sscanf(payload.c_str(), "%d:%d:%d", &L1, &L2, &L3);

        // We expect 3 values
        if ((n == 3) && (L1 > -2000 && L1 < 2000) && (L2 > -2000 && L2 < 2000) && (L3 > -2000 && L3 < 2000)) {
                // RMS currents
                CircuitMeter.Irms[0] = L1;
                CircuitMeter.Irms[1] = L2;
                CircuitMeter.Irms[2] = L3;
                CircuitMeter.CalcImeasured();
                CircuitMeter.Timeout = COMM_CIRCTIMEOUT;
        }
    } else if (topic == MQTTprefix + "/Set/HomeBatteryCurrent") {
        if (LoadBl >= 2)
            return;
        homeBatteryCurrent = payload.toInt();
        homeBatteryLastUpdate = time(NULL);
#if MODEM
    } else if (topic == MQTTprefix + "/Set/RequiredEVCCID") {
        strncpy(RequiredEVCCID, payload.c_str(), sizeof(RequiredEVCCID));
        shadowPrefs.markString("RequiredEVCCID", &RequiredEVCCID);
#endif
    } else if (topic == MQTTprefix + "/Set/ColorOff") {
        int32_t R, G, B;
        int n = sscanf(payload.c_str(), "%d,%d,%d", &R, &G, &B);

        // R,G,B is between 0..255
        if (n == 3 && (R >= 0 && R < 256) && (G >= 0 && G < 256) && (B >= 0 && B < 256)) {
            ColorOff[0] = R;
            ColorOff[1] = G;
            ColorOff[2] = B;
        }
    } else if (topic == MQTTprefix + "/Set/ColorNormal") {
        int32_t R, G, B;
        int n = sscanf(payload.c_str(), "%d,%d,%d", &R, &G, &B);

        // R,G,B is between 0..255
        if (n == 3 && (R >= 0 && R < 256) && (G >= 0 && G < 256) && (B >= 0 && B < 256)) {
            ColorNormal[0] = R;
            ColorNormal[1] = G;
            ColorNormal[2] = B;
        }
    } else if (topic == MQTTprefix + "/Set/ColorSmart") {
        int32_t R, G, B;
        int n = sscanf(payload.c_str(), "%d,%d,%d", &R, &G, &B);

        // R,G,B is between 0..255
        if (n == 3 && (R >= 0 && R < 256) && (G >= 0 && G < 256) && (B >= 0 && B < 256)) {
            ColorSmart[0] = R;
            ColorSmart[1] = G;
            ColorSmart[2] = B;
        }
    } else if (topic == MQTTprefix + "/Set/ColorSolar") {
        int32_t R, G, B;
        int n = sscanf(payload.c_str(), "%d,%d,%d", &R, &G, &B);

        // R,G,B is between 0..255
        if (n == 3 && (R >= 0 && R < 256) && (G >= 0 && G < 256) && (B >= 0 && B < 256)) {
            ColorSolar[0] = R;
            ColorSolar[1] = G;
            ColorSolar[2] = B;
        }
    } else if (topic == MQTTprefix + "/Set/ColorCustom") {
        int32_t R, G, B;
        int n = sscanf(payload.c_str(), "%d,%d,%d", &R, &G, &B);

        // R,G,B is between 0..255
        if (n == 3 && (R >= 0 && R < 256) && (G >= 0 && G < 256) && (B >= 0 && B < 256)) {
            ColorCustom[0] = R;
            ColorCustom[1] = G;
            ColorCustom[2] = B;
        }
    } else if (topic == MQTTprefix + "/Set/CableLock") {
        if (payload == "1") {
            CableLock = 1;
        } else {
            CableLock = 0;
        }
        shadowPrefs.markUChar("CableLock", &CableLock);
    } else if (topic == MQTTprefix + "/Set/EnableC2") {
        // for backwards compatibility we accept both 0-4 as string argument:
        //{ "Not present", "Always Off", "Solar Off", "Always On", "Auto" }
        uint8_t value;
        if (isdigit(payload[0])) {
            value = payload.toInt();
            if (value <=4) { //value is always >=0 because unsigned
                EnableC2 = (EnableC2_t) value;
            }
        } else {
            bool found=false;
            for (value=0; value<5; value++)
                if (payload == StrEnableC2[value]) {
                    found = true;
                    break;
                }
            if (found)
                EnableC2 = (EnableC2_t) value;
        }
        shadowPrefs.markUShort("EnableC2", &EnableC2);
    } else if (topic == MQTTprefix + "/Set/RFID") {
        // Accept RFID card via MQTT to start/stop session
        // Payload should be hex string: 12 or 14 characters for 6 or 7 byte UID
        // Examples: "010203040506" (6 bytes) or "01020304050607" (7 bytes)
        uint8_t RFIDReader = getItemValue(MENU_RFIDREADER);
        if (!RFIDReader) {
            _LOG_A("RFID reader not enabled, ignoring MQTT RFID\n");
        } else {
            String hexString = payload;
            hexString.trim();

            // Check if payload is valid hex and correct length
            bool validHex = true;
            for (size_t i = 0; i < hexString.length(); i++) {
                if (!isxdigit(hexString[i])) {
                    validHex = false;
                    break;
                }
            }

            if (!validHex) {
                _LOG_A("Invalid RFID hex string received via MQTT: %s\n", hexString.c_str());
            } else if (hexString.length() == 12 || hexString.length() == 14) {
                // Parse hex string into RFID array
                memset(RFID, 0, 8);

                if (hexString.length() == 12) {
                    // 6 byte UID (old reader format, starts at RFID[1])
                    RFID[0] = 0x01; // Family code for old reader
                    for (int i = 0; i < 6; i++) {
                        RFID[i + 1] = (uint8_t)strtol(hexString.substring(i * 2, i * 2 + 2).c_str(), NULL, 16);
                    }
                    RFID[7] = crc8((unsigned char *)RFID, 7);
                } else {
                    // 7 byte UID (new reader format)
                    for (int i = 0; i < 7; i++) {
                        RFID[i] = (uint8_t)strtol(hexString.substring(i * 2, i * 2 + 2).c_str(), NULL, 16);
                    }
                    RFID[7] = crc8((unsigned char *)RFID, 7);
                }

                _LOG_A("RFID received via MQTT: %s\n", hexString.c_str());

                // Reset RFIDstatus so CheckRFID processes the card as new
                RFIDstatus = 0;

                // Process RFID using existing logic (whitelist check, OCPP, etc.)
                CheckRFID();
            } else {
                _LOG_A("Invalid RFID length received via MQTT (expected 12 or 14 hex chars): %s\n", hexString.c_str());
            }
        }
    }

    // Make sure MQTT updates directly to prevent debounces
    lastMqttUpdate = 10;
}


//print RFID in hex format
void printRFID(char *buf) {
    if (RFID[0] == 0x01) {  // old reader 6 byte UID starts at RFID[1]
        sprintf(buf, "%02X%02X%02X%02X%02X%02X", RFID[1], RFID[2], RFID[3], RFID[4], RFID[5], RFID[6]);
    } else {
        sprintf(buf, "%02X%02X%02X%02X%02X%02X%02X", RFID[0], RFID[1], RFID[2], RFID[3], RFID[4], RFID[5], RFID[6]);
    }
}


void SetupMQTTClient() {
    // Set up subscriptions
    MQTTclient.subscribe(MQTTprefix + "/Set/#",1);
    MQTTclient.publish(MQTTprefix+"/connected", "online", true, 0);

    // Local helper: build a per-call payload buffer when state_topic /
    // command_topic / option lists need MQTTprefix or runtime values.
    char opt[256];
    const char *p = MQTTprefix.c_str();

    // sensors with device class 'current' share a static payload literal.
    const char *CURRENT = ", \"device_class\":\"current\", \"state_class\":\"measurement\", \"unit_of_measurement\":\"A\", \"value_template\":\"{{ value | int / 10 }}\"";
    MQTTclient.announce("Charge Current", "sensor", CURRENT);
    MQTTclient.announce("Max Current",    "sensor", CURRENT);
    if (MainsMeter.Type) {
        MQTTclient.announce("Mains Current L1", "sensor", CURRENT);
        MQTTclient.announce("Mains Current L2", "sensor", CURRENT);
        MQTTclient.announce("Mains Current L3", "sensor", CURRENT);
    }
    if (EVMeter.Type) {
        MQTTclient.announce("EV Current L1", "sensor", CURRENT);
        MQTTclient.announce("EV Current L2", "sensor", CURRENT);
        MQTTclient.announce("EV Current L3", "sensor", CURRENT);
    }
    if (CircuitMeter.Type) {
        MQTTclient.announce("Circuit Current L1", "sensor", CURRENT);
        MQTTclient.announce("Circuit Current L2", "sensor", CURRENT);
        MQTTclient.announce("Circuit Current L3", "sensor", CURRENT);
    }
    if (homeBatteryLastUpdate) {
        MQTTclient.announce("Home Battery Current", "sensor", CURRENT);
    }
    MQTTclient.announce("Max Sum Mains", "sensor", ", \"device_class\":\"current\", \"state_class\":\"measurement\", \"unit_of_measurement\":\"A\"");

#if MODEM
    {
        const char *SOC_PCT = ", \"unit_of_measurement\":\"%\", \"value_template\":\"{{ none if (value | int == -1) else (value | int) }}\"";
        MQTTclient.announce("EV Initial SoC",   "sensor", SOC_PCT);
        MQTTclient.announce("EV Full SoC",      "sensor", SOC_PCT);
        MQTTclient.announce("EV Computed SoC",  "sensor", SOC_PCT);
        MQTTclient.announce("EV Remaining SoC", "sensor", SOC_PCT);
    }
    MQTTclient.announce("EV Time Until Full", "sensor",
        ", \"device_class\":\"duration\", \"unit_of_measurement\":\"m\", \"value_template\":\"{{ none if (value | int == -1) else (value | int / 60) | round }}\"");
    {
        const char *EN_OR_NONE = ", \"device_class\":\"energy\", \"unit_of_measurement\":\"Wh\", \"value_template\":\"{{ none if (value | int == -1) else (value | int) }}\"";
        MQTTclient.announce("EV Energy Capacity", "sensor", EN_OR_NONE);
        MQTTclient.announce("EV Energy Request",  "sensor", EN_OR_NONE);
    }
    MQTTclient.announce("EVCCID", "sensor", ", \"value_template\":\"{{ none if (value == '') else value }}\"");
    snprintf(opt, sizeof(opt),
        ", \"state_topic\":\"%s/RequiredEVCCID\", \"command_topic\":\"%s/Set/RequiredEVCCID\"", p, p);
    MQTTclient.announce("Required EVCCID", "text", opt);
#endif

    {
        const char *EN_TOTAL = ", \"device_class\":\"energy\", \"unit_of_measurement\":\"Wh\", \"state_class\":\"total_increasing\"";
        if (MainsMeter.Type) {
            MQTTclient.announce("Mains Import Active Energy", "sensor", EN_TOTAL);
            MQTTclient.announce("Mains Export Active Energy", "sensor", EN_TOTAL);
        }
        if (EVMeter.Type) {
            MQTTclient.announce("EV Import Active Energy", "sensor", EN_TOTAL);
            MQTTclient.announce("EV Export Active Energy", "sensor", EN_TOTAL);
            MQTTclient.announce("EV Charge Power", "sensor",
                ", \"device_class\":\"power\", \"unit_of_measurement\":\"W\", \"state_class\":\"measurement\"");
            MQTTclient.announce("EV Energy Charged",       "sensor", EN_TOTAL);
            MQTTclient.announce("EV Total Energy Charged", "sensor", EN_TOTAL);
        }
        if (CircuitMeter.Type) {
            MQTTclient.announce("Circuit Import Active Energy", "sensor", EN_TOTAL);
            MQTTclient.announce("Circuit Export Active Energy", "sensor", EN_TOTAL);
            MQTTclient.announce("Circuit Power", "sensor",
                ", \"device_class\":\"power\", \"unit_of_measurement\":\"W\", \"state_class\":\"measurement\"");
            MQTTclient.announce("Circuit Total Energy", "sensor", EN_TOTAL);
        }
    }

    // sensor entities without device_class or unit_of_measurement
    MQTTclient.announce("EV Plug State", "sensor", "");
    MQTTclient.announce("Access",        "sensor", "");
    MQTTclient.announce("State",         "sensor", "");
    MQTTclient.announce("StateID",       "sensor", "");
    MQTTclient.announce("RFID",          "sensor", "");
    MQTTclient.announce("RFIDLastRead",  "sensor", "");
    MQTTclient.announce("NrOfPhases",    "sensor", "");
    MQTTclient.announce("OCPP",           "sensor", "");
    MQTTclient.announce("OCPPConnection", "sensor", "");

    // LED color text entities: build state_topic/command_topic with snprintf.
    #define ANN_LED(label, slug) do { \
        snprintf(opt, sizeof(opt), \
            ", \"state_topic\":\"%s/LEDColor" slug "\", \"command_topic\":\"%s/Set/Color" slug "\"", p, p); \
        MQTTclient.announce("LED Color " label, "text", opt); \
    } while (0)
    ANN_LED("Off",    "Off");
    ANN_LED("Normal", "Normal");
    ANN_LED("Smart",  "Smart");
    ANN_LED("Solar",  "Solar");
    ANN_LED("Custom", "Custom");
    #undef ANN_LED

    snprintf(opt, sizeof(opt),
        ", \"state_topic\":\"%s/CustomButton\", \"command_topic\":\"%s/Set/CustomButton\", \"options\":[\"On\", \"Off\"]", p, p);
    MQTTclient.announce("Custom Button", "select", opt);

    MQTTclient.announce("SolarStopTimer",    "sensor", ", \"device_class\":\"duration\", \"unit_of_measurement\":\"s\"");
    MQTTclient.announce("Max Sum Mains Time","sensor", ", \"device_class\":\"duration\", \"unit_of_measurement\":\"min\"");

    // diagnostic sensors
    MQTTclient.announce("Error",      "sensor", ", \"entity_category\":\"diagnostic\"");
    MQTTclient.announce("WiFi SSID",  "sensor", ", \"entity_category\":\"diagnostic\"");
    MQTTclient.announce("WiFi BSSID", "sensor", ", \"entity_category\":\"diagnostic\"");
    MQTTclient.announce("WiFi RSSI",  "sensor",
        ", \"entity_category\":\"diagnostic\", \"device_class\":\"signal_strength\", \"unit_of_measurement\":\"dBm\", \"state_class\":\"measurement\"");
    MQTTclient.announce("ESP Temp",   "sensor",
        ", \"entity_category\":\"diagnostic\", \"device_class\":\"temperature\", \"unit_of_measurement\":\"°C\", \"state_class\":\"measurement\"");
    MQTTclient.announce("ESP Uptime", "sensor",
        ", \"entity_category\":\"diagnostic\", \"device_class\":\"duration\", \"unit_of_measurement\":\"s\", \"state_class\":\"measurement\", \"entity_registry_enabled_default\":\"False\"");

#if MODEM
    MQTTclient.announce("CP PWM", "sensor",
        ", \"unit_of_measurement\":\"%\", \"value_template\":\"{{ (value | int / 1024 * 100) | round(0) }}\"");
    snprintf(opt, sizeof(opt),
        ", \"value_template\":\"{{ none if (value | int == -1) else (value | int / 1024 * 100) | round }}\""
        ", \"command_topic\":\"%s/Set/CPPWMOverride\", \"min\":\"-1\", \"max\":\"100\", \"mode\":\"slider\""
        ", \"command_template\":\"{{ (value | int * 1024 / 100) | round }}\"", p);
    MQTTclient.announce("CP PWM Override", "number", opt);
#endif

    // select entities, overriding automatic state_topic:
    snprintf(opt, sizeof(opt),
        ", \"state_topic\":\"%s/Mode\", \"command_topic\":\"%s/Set/Mode\""
        ", \"options\":[\"Off\", \"Normal\", \"Smart\", \"Solar\", \"Pause\"]", p, p);
    MQTTclient.announce("Mode", "select", opt);

    snprintf(opt, sizeof(opt),
        ", \"state_topic\":\"%s/EnableC2\", \"command_topic\":\"%s/Set/EnableC2\""
        ", \"options\":[\"Not present\", \"Always Off\", \"Solar Off\", \"Always On\", \"Auto\"]", p, p);
    MQTTclient.announce("EnableC2", "select", opt);

    // number entities:
    snprintf(opt, sizeof(opt),
        ", \"command_topic\":\"%s/Set/CurrentOverride\", \"min\":\"0\", \"max\":\"%u\", \"mode\":\"slider\""
        ", \"value_template\":\"{{ value | int / 10 if value | is_number else none }}\""
        ", \"command_template\":\"{{ value | int * 10 }}\"", p, (unsigned)MaxCurrent);
    MQTTclient.announce("Charge Current Override", "number", opt);

    // Cable Lock:
    snprintf(opt, sizeof(opt),
        ", \"cablelock_topic\":\"%s/CableLock\", \"command_topic\":\"%s/Set/CableLock\""
        ", \"options\":[\"0\", \"1\"]", p, p);
    MQTTclient.announce("Cable Lock", "select", opt);
}

void mqttPublishData() {
    lastMqttUpdate = 0;

    // Local helpers: build the prefixed topic on the stack so we don't burn
    // ~50 String reallocations every MQTT publish cycle. Topic length is
    // bounded by MQTTprefix (small) + a literal suffix; 96 bytes is plenty.
    auto mqPub  = [](const char *suffix, const char *value, size_t vlen, bool retain, int qos) {
        char t[96];
        int n = snprintf(t, sizeof(t), "%s%s", MQTTprefix.c_str(), suffix);
        if (n > 0 && n < (int)sizeof(t)) MQTTclient.publish(t, value, vlen, retain, qos);
    };
    auto mqPubI = [&](const char *suffix, int32_t v, bool retain, int qos) {
        char b[12]; int n = snprintf(b, sizeof(b), "%ld", (long)v);
        if (n > 0) mqPub(suffix, b, (size_t)n, retain, qos);
    };
    auto mqPubS = [&](const char *suffix, const char *v, bool retain, int qos) {
        mqPub(suffix, v, strlen(v), retain, qos);
    };

        if (MainsMeter.Type) {
            mqPubI("/MainsCurrentL1", MainsMeter.Irms[0], false, 0);
            mqPubI("/MainsCurrentL2", MainsMeter.Irms[1], false, 0);
            mqPubI("/MainsCurrentL3", MainsMeter.Irms[2], false, 0);
            if (MainsMeter.Import_active_energy) //only export when not zero, because after boot it is zero = empty value
                mqPubI("/MainsImportActiveEnergy", MainsMeter.Import_active_energy, false, 0);
            if (MainsMeter.Export_active_energy) //only export when not zero, because after boot it is zero = empty value
                mqPubI("/MainsExportActiveEnergy", MainsMeter.Export_active_energy, false, 0);
        }
        if (EVMeter.Type) {
            mqPubI("/EVCurrentL1", EVMeter.Irms[0], false, 0);
            mqPubI("/EVCurrentL2", EVMeter.Irms[1], false, 0);
            mqPubI("/EVCurrentL3", EVMeter.Irms[2], false, 0);
            if (EVMeter.Import_active_energy) //only export when not zero, because after boot it is zero = empty value
                mqPubI("/EVImportActiveEnergy", EVMeter.Import_active_energy, false, 0);
            if (EVMeter.Export_active_energy) //only export when not zero, because after boot it is zero = empty value
                mqPubI("/EVExportActiveEnergy", EVMeter.Export_active_energy, false, 0);
        }
        if (CircuitMeter.Type) {
            mqPubI("/CircuitCurrentL1", CircuitMeter.Irms[0], false, 0);
            mqPubI("/CircuitCurrentL2", CircuitMeter.Irms[1], false, 0);
            mqPubI("/CircuitCurrentL3", CircuitMeter.Irms[2], false, 0);
            if (CircuitMeter.Import_active_energy) //only export when not zero, because after boot it is zero = empty value
                mqPubI("/CircuitImportActiveEnergy", CircuitMeter.Import_active_energy, false, 0);
            if (CircuitMeter.Export_active_energy) //only export when not zero, because after boot it is zero = empty value
                mqPubI("/CircuitExportActiveEnergy", CircuitMeter.Export_active_energy, false, 0);
            mqPubI("/CircuitPower", CircuitMeter.PowerMeasured, false, 0);
            mqPubI("/CircuitTotalEnergy", CircuitMeter.Energy, false, 0);
        }
        mqPubI("/ESPTemp", TempEVSE, false, 0);
        mqPubS("/Mode", AccessStatus == OFF ? "Off" : AccessStatus == PAUSE ? "Pause" : Mode > 3 ? "N/A" : StrMode[Mode], true, 0);
        mqPubI("/MaxCurrent", MaxCurrent * 10, true, 0);
        mqPubI("/MaxSumMains", MaxSumMains, true, 0);
        mqPubI("/MaxSumMainsTime", MaxSumMainsTime, true, 0);
        mqPubS("/CustomButton", CustomButton ? "On" : "Off", false, 0);
        mqPubI("/ChargeCurrent", Balanced[0], true, 0);
        mqPubI("/ChargeCurrentOverride", OverrideCurrent, true, 0);
        mqPubI("/NrOfPhases", Nr_Of_Phases_Charging, true, 0);
        mqPubS("/Access", AccessStatus == OFF ? "Deny" : AccessStatus == ON ? "Allow" : AccessStatus == PAUSE ? "Pause" : "N/A", true, 0);
        mqPubS("/RFID", !RFIDReader ? "Not Installed" : RFIDstatus >= 8 ? "NOSTATUS" : StrRFIDStatusWeb[RFIDstatus], true, 0);
        mqPubS("/EnableC2", StrEnableC2[EnableC2], true, 0);
        if (RFIDReader) {
            char buf[15];
            printRFID(buf);
            mqPubS("/RFIDLastRead", buf, true, 0);
        }
        mqPubS("/State", getStateNameWeb(State), true, 0);
        //try evcc.io
        mqPubS("/StateID", getStateName(State), true, 0);
        mqPubS("/Error", getErrorNameWeb(ErrorFlags), true, 0);
        mqPubS("/EVPlugState", (pilot != PILOT_12V) ? "Connected" : "Disconnected", true, 0);
        mqPubS("/WiFiSSID", WiFi.SSID().c_str(), true, 0);
        mqPubS("/WiFiBSSID", WiFi.BSSIDstr().c_str(), true, 0);
#if MODEM
        mqPubI("/CPPWM", CurrentPWM, false, 0);
        if (CPDutyOverride) mqPubI("/CPPWMOverride", CurrentPWM, true, 0);
        else                mqPubS("/CPPWMOverride", "-1", true, 0);
        mqPubI("/EVInitialSoC", InitialSoC, true, 0);
        mqPubI("/EVFullSoC", FullSoC, true, 0);
        mqPubI("/EVComputedSoC", ComputedSoC, true, 0);
        mqPubI("/EVRemainingSoC", RemainingSoC, true, 0);
        mqPubI("/EVTimeUntilFull", TimeUntilFull, false, 0);
        mqPubI("/EVEnergyCapacity", EnergyCapacity, true, 0);
        mqPubI("/EVEnergyRequest", EnergyRequest, true, 0);
        mqPubS("/EVCCID", EVCCID, true, 0);
        mqPubS("/RequiredEVCCID", RequiredEVCCID, true, 0);
#endif
        if (EVMeter.Type) {
            mqPubI("/EVChargePower", EVMeter.PowerMeasured, false, 0);
            mqPubI("/EVEnergyCharged", EVMeter.EnergyCharged, true, 0);
            if (EVMeter.Energy) //only export when not zero, because after boot it is zero = empty value
                mqPubI("/EVTotalEnergyCharged", EVMeter.Energy, false, 0);
        }
        if (homeBatteryLastUpdate)
            mqPubI("/HomeBatteryCurrent", homeBatteryCurrent, false, 0);
        mqPubS("/OCPP", OcppMode ? "Enabled" : "Disabled", true, 0);
        mqPubS("/OCPPConnection", (OcppWsClient && OcppWsClient->isConnected()) ? "Connected" : "Disconnected", false, 0);
        {
            // RGB values: build "R,G,B" on the stack.
            char vbuf[16];
            #define PUB_RGB(name, arr) do { \
                int vl = snprintf(vbuf, sizeof(vbuf), "%u,%u,%u", arr[0], arr[1], arr[2]); \
                mqPub(name, vbuf, (size_t)vl, true, 0); \
            } while (0)
            PUB_RGB("/LEDColorOff",    ColorOff);
            PUB_RGB("/LEDColorNormal", ColorNormal);
            PUB_RGB("/LEDColorSmart",  ColorSmart);
            PUB_RGB("/LEDColorSolar",  ColorSolar);
            PUB_RGB("/LEDColorCustom", ColorCustom);
            #undef PUB_RGB
        }
        if (Lock != 0) {
            mqPubI("/CableLock", CableLock, true, 0);
        }
        mqPubI("/ESPUptime", (int32_t)(esp_timer_get_time() / 1000000), false, 0);
        mqPubI("/WiFiRSSI", WiFi.RSSI(), false, 0);
        mqPubI("/LoadBl", LoadBl, true, 0);
        mqPubS("/PairingPin", PairingPin.c_str(), true, 0);
        mqPubI("/SolarStopTimer", SolarStopTimer, false, 0);
}

// SmartEVSE server MQTT client setup - subscribe to Set topics
void SetupMQTTClientSmartEVSE() {
    // MQTTSmartEVSEprefix is initialized in MQTTclientSmartEVSE.connect()
    MQTTclientSmartEVSE.subscribe(MQTTSmartEVSEprefix + "/Set/CurrentOverride", 1);
    MQTTclientSmartEVSE.subscribe(MQTTSmartEVSEprefix + "/Set/Mode", 1);
    MQTTclientSmartEVSE.subscribe(MQTTSmartEVSEprefix + "/App/Status", 1);
    MQTTclientSmartEVSE.publish(MQTTSmartEVSEprefix + "/connected", "online", true, 0);
    mqttSmartEVSEPublishData();
}

// SmartEVSE server MQTT publish data; this is for the APP
void mqttSmartEVSEPublishData() {
    if (!MQTTclientSmartEVSE.connected) return;
    
    // MQTTSmartEVSEprefix is initialized in MQTTclientSmartEVSE.connect()
    MQTTclientSmartEVSE.publish(MQTTSmartEVSEprefix + "/Version", String(VERSION), true, 0);
    MQTTclientSmartEVSE.publish(MQTTSmartEVSEprefix + "/Access", AccessStatus == OFF ? "Deny" : AccessStatus == ON ? "Allow" : AccessStatus == PAUSE ? "Pause" : "N/A", true, 0);
    MQTTclientSmartEVSE.publish(MQTTSmartEVSEprefix + "/ChargeCurrent", String(Balanced[0]), true, 0);
    MQTTclientSmartEVSE.publish(MQTTSmartEVSEprefix + "/ChargeCurrentOverride", String(OverrideCurrent), true, 0);
    MQTTclientSmartEVSE.publish(MQTTSmartEVSEprefix + "/Mode", AccessStatus == OFF ? "Off" : AccessStatus == PAUSE ? "Pause" : Mode > 3 ? "N/A" : StrMode[Mode], true, 0);
    MQTTclientSmartEVSE.publish(MQTTSmartEVSEprefix + "/NrOfPhases", String(Nr_Of_Phases_Charging), true, 0);
    MQTTclientSmartEVSE.publish(MQTTSmartEVSEprefix + "/State", getStateNameWeb(State), true, 0);
    MQTTclientSmartEVSE.publish(MQTTSmartEVSEprefix + "/Error", getErrorNameWeb(ErrorFlags), true, 0);
    MQTTclientSmartEVSE.publish(MQTTSmartEVSEprefix + "/LoadBl", String(LoadBl), true, 0);
    MQTTclientSmartEVSE.publish(MQTTSmartEVSEprefix + "/SolarStopTimer", String(SolarStopTimer), false, 0);
    if (MainsMeter.Type) {
        MQTTclientSmartEVSE.publish(MQTTSmartEVSEprefix + "/MainsCurrentL1", String(MainsMeter.Irms[0]), false, 0);
        MQTTclientSmartEVSE.publish(MQTTSmartEVSEprefix + "/MainsCurrentL2", String(MainsMeter.Irms[1]), false, 0);
        MQTTclientSmartEVSE.publish(MQTTSmartEVSEprefix + "/MainsCurrentL3", String(MainsMeter.Irms[2]), false, 0);
    }
    if (EVMeter.Type) {
        MQTTclientSmartEVSE.publish(MQTTSmartEVSEprefix + "/EVChargePower", String(EVMeter.PowerMeasured), false, 0);
        MQTTclientSmartEVSE.publish(MQTTSmartEVSEprefix + "/EVEnergyCharged", String(EVMeter.EnergyCharged), true, 0);
        if (EVMeter.Import_active_energy) //only export when not zero, because after boot it is zero = empty value
            MQTTclientSmartEVSE.publish(MQTTSmartEVSEprefix + "/EVImportActiveEnergy", String(EVMeter.Import_active_energy), false, 0);
    }
    MQTTclientSmartEVSE.publish(MQTTSmartEVSEprefix + "/PairingPin", PairingPin, true, 0);
    MQTTclientSmartEVSE.publish(MQTTSmartEVSEprefix + "/MaxCurrent", String(MaxCurrent * 10), true, 0);
}
#endif


/**
 * Validate setting ranges and dependencies
 */
void validate_settings(void) {
    uint8_t i;
    uint16_t value;

    // If value is out of range, reset it to default value
    for (i = MENU_ENTER + 1;i < MENU_EXIT; i++){
        value = getItemValue(i);
    //    _LOG_A("value %s set to %i\n",MenuStr[i].LCD, value );
        if (value > MenuStr[i].Max || value < MenuStr[i].Min) {
            value = MenuStr[i].Default;
    //        _LOG_A("set default value for %s to %i\n",MenuStr[i].LCD, value );
            setItemValue(i, value);
        }
    }

    // Sensorbox v2 has always address 0x0A
    if (MainsMeter.Type == EM_SENSORBOX) MainsMeter.Address = 0x0A;
    
    // Erase all RFID cards from ram + eeprom if set to EraseAll
    if (RFIDReader == 5) {
        DeleteAllRFID();
        setItemValue(MENU_RFIDREADER, 0);                                       // RFID Reader Disabled
    }
    if (LoadBl >= 2 && EnableC2 == AUTO) {                                      // AUTO not supported on slaves
        EnableC2 = NOT_PRESENT;
    }

    // Update master node config; for v4 this is taken care of when receiving the EVMeterType/Address
    if (LoadBl < 2) {
        Node[0].EVMeter = EVMeter.Type;
        Node[0].EVAddress = EVMeter.Address;
    }
    // Default to modbus input registers
    if (EMConfig[EM_CUSTOM].Function != 3) EMConfig[EM_CUSTOM].Function = 4;

    // Backward compatibility < 2.20
    if (EMConfig[EM_CUSTOM].IRegister == 8 || EMConfig[EM_CUSTOM].URegister == 8 || EMConfig[EM_CUSTOM].PRegister == 8 || EMConfig[EM_CUSTOM].ERegister == 8) {
        EMConfig[EM_CUSTOM].DataType = MB_DATATYPE_FLOAT32;
        EMConfig[EM_CUSTOM].IRegister = 0;
        EMConfig[EM_CUSTOM].URegister = 0;
        EMConfig[EM_CUSTOM].PRegister = 0;
        EMConfig[EM_CUSTOM].ERegister = 0;
    }

    // If the address of the MainsMeter or EVmeter on a Node has changed, we must re-register the Modbus workers.
    if (LoadBl > 1) {
        if (EVMeter.Type && EVMeter.Type != EM_API && EVMeter.Type != EM_HOMEWIZARD) MBserver.registerWorker(EVMeter.Address, ANY_FUNCTION_CODE, &MBEVMeterResponse);
    }
    MainsMeter.setTimeout(COMM_TIMEOUT);
    EVMeter.setTimeout(COMM_TIMEOUT);                                             // Short Delay, to clear the error message for ~10 seconds.
    CircuitMeter.setTimeout(COMM_CIRCTIMEOUT);
}


// Returns the "intervals" part as a JSON string (array only)
// Example output: [{"start":300,"power":11000},{"start":960,"power":3680}]
String GetIntervalString(void) {
    // intervals_json cache is 128 bytes; 512 of ArduinoJson pool fits ~8 entries (plenty).
    StaticJsonDocument<512> tempDoc;            // Stack-allocated
    JsonArray arr = tempDoc.to<JsonArray>();    // Root is directly an array

    CapacityNode* n = first_interval;
    while (n) {
        JsonObject obj = arr.createNestedObject();
        obj["start"] = n->start_minutes;
        obj["power"] = n->max_power_watts;
        n = n->next;
    }

    String jsonResult;
    serializeJson(arr, jsonResult);             // Compact serialization

    return jsonResult;
}


// Puts a JSON string into the capacitynode structure
void SetIntervalString(String jsonStr) {
    StaticJsonDocument<512> doc;
    DeserializationError error = deserializeJson(doc, jsonStr);
    if (error) {
        _LOG_A("DeserializeJson() failed: %s.\n", error.c_str());
    } else if (doc.is<JsonArray>()) {
        // free_intervals();
        int count = 0;
        CapacityNode* current = first_interval;
        while (current) {
            CapacityNode* temp = current;
            current = current->next;
            free(temp);
            count++;
        }
        first_interval = nullptr;
        _LOG_V("Freed %d interval nodes\n", count);
        CapacityNode* tail = nullptr;
        JsonArray arr = doc.as<JsonArray>();
        // parse commandline
        for (JsonVariant v : arr) {
            JsonObject obj = v.as<JsonObject>();
            if (!obj["start"].is<uint16_t>() || !obj["power"].is<int32_t>()) continue;
            uint16_t start = obj["start"].as<uint16_t>();
            int32_t  power = obj["power"].as<int32_t>();

            if (start > 1439) continue;

            CapacityNode* node = (CapacityNode*)malloc(sizeof(CapacityNode));
            if (!node) break;

            node->start_minutes   = start;
            node->max_power_watts = power;
            node->next            = nullptr;

            if (!first_interval) {
                first_interval = node;
            } else {
                tail->next = node;
            }
            tail = node;
        }

    }
}


void read_settings() {
    
    // Open preferences. true = read only,  false = read/write
    // If "settings" does not exist, it will be created, and initialized with the default values
    if (preferences.begin("settings", false) ) {                                
        bool Initialized = preferences.isKey("Config");
        Config = preferences.getUChar("Config", CONFIG); 
        Lock = preferences.getUChar("Lock", LOCK); 
        Mode = preferences.getUChar("Mode", MODE); 
        AccessStatus = (AccessStatus_t) preferences.getUChar("Access", ON);
        if (preferences.isKey("CardOffset")) {
            CardOffset = preferences.getUChar("CardOffset", CARD_OFFSET);
            //write the old 8 bits value to the new 16 bits value
            preferences.putUShort("CardOffs16", CardOffset);
            preferences.remove("CardOffset");
        }
        else
            CardOffset = preferences.getUShort("CardOffs16", CARD_OFFSET);
        LoadBl = preferences.getUChar("LoadBl", LOADBL); 
        MaxMains = preferences.getUShort("MaxMains", MAX_MAINS); 
        MaxSumMains = preferences.getUShort("MaxSumMains", MAX_SUMMAINS);
        if (!preferences.isKey("CapacityMode")) {
            //old firmware has not yet introduced CapacityMode, so do it here:
            if (MaxSumMains) //enabled, so CapacityMode FIXED
                preferences.putUShort("CapacityMode", FIXED);
            else //disabled so CapacityMode CAP_DISABLED
                preferences.putUShort("CapacityMode", CAP_DISABLED);
        }
        CapacityMode = (CapacityMode_t) preferences.getUShort("CapacityMode", CAP_DISABLED);
        MaxSumMainsTime = preferences.getUShort("MaxSumMainsTime", MAX_SUMMAINSTIME);
        MaxCurrent = preferences.getUShort("MaxCurrent", MAX_CURRENT); 
        MinCurrent = preferences.getUShort("MinCurrent", MIN_CURRENT); 
        MaxCircuit = preferences.getUShort("MaxCircuit", MAX_CIRCUIT); 
        Switch = preferences.getUChar("Switch", SWITCH); 
        RCmon = preferences.getUChar("RCmon", RC_MON); 
        StartCurrent = preferences.getUShort("StartCurrent", START_CURRENT); 
        StopTime = preferences.getUShort("StopTime", STOP_TIME); 
        ImportCurrent = preferences.getUShort("ImportCurrent",IMPORT_CURRENT);
        Grid = preferences.getUChar("Grid",GRID);
        SB2_WIFImode = preferences.getUChar("SB2WIFImode",SB2_WIFI_MODE);
        RFIDReader = preferences.getUChar("RFIDReader",RFID_READER);

        MainsMeter.Type = preferences.getUChar("MainsMeter", MAINS_METER);
        MainsMeter.Address = preferences.getUChar("MainsMAddress",MAINS_METER_ADDRESS);
        strncpy(MainsMeter.DeviceHostName, preferences.getString("MainsHostName", "").c_str(), sizeof(MainsMeter.DeviceHostName));
        MainsMeter.DeviceHostName[sizeof(MainsMeter.DeviceHostName) - 1] = '\0';
        MainsMeter.HostMenuSelection = 1; // Ensure HostMenuSelection is initialized to show the current saved hostname
        EVMeter.Type = preferences.getUChar("EVMeter",EV_METER);
        EVMeter.Address = preferences.getUChar("EVMeterAddress",EV_METER_ADDRESS);
        strncpy(EVMeter.DeviceHostName, preferences.getString("EVMeterHostName", "").c_str(), sizeof(EVMeter.DeviceHostName));
        EVMeter.DeviceHostName[sizeof(EVMeter.DeviceHostName) - 1] = '\0';
        EVMeter.HostMenuSelection = 1; // Ensure HostMenuSelection is initialized to show the current saved hostname
        CircuitMeter.Type = preferences.getUChar("CircuitMeter",CIRCUIT_METER);
        CircuitMeter.Address = preferences.getUChar("CircuitMAddress",CIRCUIT_METER_ADDRESS);
        strncpy(CircuitMeter.DeviceHostName, preferences.getString("CircuitHostName", "").c_str(), sizeof(CircuitMeter.DeviceHostName));
        CircuitMeter.DeviceHostName[sizeof(CircuitMeter.DeviceHostName) - 1] = '\0';
        CircuitMeter.HostMenuSelection = 1; // Ensure HostMenuSelection is initialized to show the current saved hostname
        EMConfig[EM_CUSTOM].Endianness = preferences.getUChar("EMEndianness",EMCUSTOM_ENDIANESS);
        EMConfig[EM_CUSTOM].IRegister = preferences.getUShort("EMIRegister",EMCUSTOM_IREGISTER);
        EMConfig[EM_CUSTOM].IDivisor = preferences.getUChar("EMIDivisor",EMCUSTOM_IDIVISOR);
        EMConfig[EM_CUSTOM].URegister = preferences.getUShort("EMURegister",EMCUSTOM_UREGISTER);
        EMConfig[EM_CUSTOM].UDivisor = preferences.getUChar("EMUDivisor",EMCUSTOM_UDIVISOR);
        EMConfig[EM_CUSTOM].PRegister = preferences.getUShort("EMPRegister",EMCUSTOM_PREGISTER);
        EMConfig[EM_CUSTOM].PDivisor = preferences.getUChar("EMPDivisor",EMCUSTOM_PDIVISOR);
        EMConfig[EM_CUSTOM].ERegister = preferences.getUShort("EMERegister",EMCUSTOM_EREGISTER);
        EMConfig[EM_CUSTOM].EDivisor = preferences.getUChar("EMEDivisor",EMCUSTOM_EDIVISOR);
        EMConfig[EM_CUSTOM].DataType = (mb_datatype)preferences.getUChar("EMDataType",EMCUSTOM_DATATYPE);
        EMConfig[EM_CUSTOM].Function = preferences.getUChar("EMFunction",EMCUSTOM_FUNCTION);
        WIFImode = preferences.getUChar("WIFImode",WIFI_MODE);
        DelayedStartTime.epoch2 = preferences.getULong("DelayedStartTim", DELAYEDSTARTTIME); //epoch2 is 4 bytes long on arduino; NVS key has reached max size
        DelayedStopTime.epoch2 = preferences.getULong("DelayedStopTime", DELAYEDSTOPTIME);    //epoch2 is 4 bytes long on arduino
        DelayedRepeat = preferences.getUShort("DelayedRepeat", 0);
        LCDlock = preferences.getUChar("LCDlock", LCD_LOCK);
        CableLock = preferences.getUChar("CableLock", CABLE_LOCK);
        LCDPin = preferences.getUShort("LCDPin", 0);
        AutoUpdate = preferences.getUChar("AutoUpdate", AUTOUPDATE);
        MQTTSmartServer = preferences.getBool("MQTTSmartServer", APPSERVER);

        EnableC2 = (EnableC2_t) preferences.getUShort("EnableC2", ENABLE_C2);
        String Interval = preferences.getString("intervals_json", "");
        SetIntervalString(Interval);
#if MODEM
        strncpy(RequiredEVCCID, preferences.getString("RequiredEVCCID", "").c_str(), sizeof(RequiredEVCCID));
#endif
        maxTemp = preferences.getUShort("maxTemp", MAX_TEMPERATURE);
        LedMode = preferences.getUChar("LedMode", 0);
        OcppMode = preferences.getUChar("OcppMode", OCPP_MODE);
        WebhookEnabled = preferences.getUChar("WebhookEnabled", WEBHOOK_ENABLED_DEFAULT);
        strncpy(WebhookUrl, preferences.getString("WebhookUrl", "").c_str(), sizeof(WebhookUrl) - 1);
        WebhookUrl[sizeof(WebhookUrl) - 1] = '\0';
        strncpy(WebhookToken, preferences.getString("WebhookToken", "").c_str(), sizeof(WebhookToken) - 1);
        WebhookToken[sizeof(WebhookToken) - 1] = '\0';
        strncpy(WebhookCustomerRef, preferences.getString("WebhookCustomerRef", "").c_str(), sizeof(WebhookCustomerRef) - 1);
        WebhookCustomerRef[sizeof(WebhookCustomerRef) - 1] = '\0';
        strncpy(WebhookChargerId, preferences.getString("WebhookChargerId", "").c_str(), sizeof(WebhookChargerId) - 1);
        WebhookChargerId[sizeof(WebhookChargerId) - 1] = '\0';
        strncpy(WebhookTemplate, preferences.getString("WebhookTemplate", WEBHOOK_DEFAULT_TEMPLATE).c_str(), sizeof(WebhookTemplate) - 1);
        WebhookTemplate[sizeof(WebhookTemplate) - 1] = '\0';

        preferences.end();                                  

        // Store settings when not initialized
        if (!Initialized) write_settings();

    } else {
        _LOG_A("Can not open preferences!\n");
    }
}

void write_settings(void) {

    validate_settings();

    // Only write values that have actually changed from cached values
    PREFS_PUT_UCHAR_IF_CHANGED("Config", Config);
    PREFS_PUT_UCHAR_IF_CHANGED("Lock", Lock);
    PREFS_PUT_UCHAR_IF_CHANGED("Mode", Mode);
    PREFS_PUT_UCHAR_IF_CHANGED("Access", AccessStatus);
    PREFS_PUT_USHORT_IF_CHANGED("CardOffs16", CardOffset);
    PREFS_PUT_ULONG_IF_CHANGED("DelayedStartTim", DelayedStartTime.epoch2);
    PREFS_PUT_ULONG_IF_CHANGED("DelayedStopTime", DelayedStopTime.epoch2);
    PREFS_PUT_USHORT_IF_CHANGED("DelayedRepeat", DelayedRepeat);
    PREFS_PUT_UCHAR_IF_CHANGED("LoadBl", LoadBl);
    PREFS_PUT_USHORT_IF_CHANGED("MaxMains", MaxMains);
    PREFS_PUT_USHORT_IF_CHANGED("MaxSumMains", MaxSumMains);
    PREFS_PUT_USHORT_IF_CHANGED("MaxSumMainsTime", MaxSumMainsTime);
    PREFS_PUT_USHORT_IF_CHANGED("MaxCurrent", MaxCurrent);
    PREFS_PUT_USHORT_IF_CHANGED("MinCurrent", MinCurrent);
    PREFS_PUT_USHORT_IF_CHANGED("MaxCircuit", MaxCircuit);
    PREFS_PUT_UCHAR_IF_CHANGED("Switch", Switch);
    PREFS_PUT_UCHAR_IF_CHANGED("RCmon", RCmon);
    PREFS_PUT_USHORT_IF_CHANGED("StartCurrent", StartCurrent);
    PREFS_PUT_USHORT_IF_CHANGED("StopTime", StopTime);
    PREFS_PUT_USHORT_IF_CHANGED("ImportCurrent", ImportCurrent);
    PREFS_PUT_UCHAR_IF_CHANGED("Grid", Grid);
    PREFS_PUT_UCHAR_IF_CHANGED("SB2WIFImode", SB2_WIFImode);
    PREFS_PUT_UCHAR_IF_CHANGED("RFIDReader", RFIDReader);

    PREFS_PUT_UCHAR_IF_CHANGED("MainsMeter", MainsMeter.Type);
    PREFS_PUT_UCHAR_IF_CHANGED("MainsMAddress", MainsMeter.Address);
    PREFS_PUT_STRING_IF_CHANGED("MainsHostName", MainsMeter.DeviceHostName);
    PREFS_PUT_UCHAR_IF_CHANGED("EVMeter", EVMeter.Type);
    PREFS_PUT_UCHAR_IF_CHANGED("EVMeterAddress", EVMeter.Address);
    PREFS_PUT_STRING_IF_CHANGED("EVMeterHostName", EVMeter.DeviceHostName);
    PREFS_PUT_STRING_IF_CHANGED("CircuitHostName", CircuitMeter.DeviceHostName);
    PREFS_PUT_UCHAR_IF_CHANGED("CircuitMeter", CircuitMeter.Type);
