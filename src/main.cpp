#define PIXY_SUPPORT 1
#define MQTT_SUPPORT 0
/********************************************************************/
/* PIXY  PIXY  PIXY  PIXY  PIXY  PIXY  PIXY  PIXY  PIXY  PIXY  PIXY */
/********************************************************************/
#if(PIXY_SUPPORT)
#include <Pixy2.h>
// This is the main Pixy object 
Pixy2 pixy;
#endif

/********************************************************************/
/* TIMER  TIMER  TIMER  TIMER  TIMER  TIMER  TIMER  TIMER  TIMER    */
/********************************************************************/

#define TIMER_INTERRUPT_DEBUG         0
#define _TIMERINTERRUPT_LOGLEVEL_     0
// Select a Timer Clock
#define USING_TIM_DIV1                true           // for shortest and most accurate timer
#define USING_TIM_DIV16               false           // for medium time and medium accurate timer
#define USING_TIM_DIV256              false            // for longest timer but least accurate. Default

#include "ESP8266TimerInterrupt.h"
#include "ESP8266_ISR_Timer.h"
#include "Pixy2.h"

#define ONE_SLICE_TIMING    500    //500us
#define TOTAL_SLICES_TIMING 20000  //20ms for Servo
#define NUM_SLICE   (TOTAL_SLICES_TIMING/ONE_SLICE_TIMING)
#define MIN_SLICE   (ONE_SLICE_TIMING/2)
#define MAX_SLICE   (ONE_SLICE_TIMING*3/2)

#define C_1ms_us    2
#define C_2ms_us    4
#define C_5ms_us    10
#define C_10ms_us   20
#define C_25ms_us   50
#define C_50ms_us   100
#define C_100ms_us  200
#define C_250ms_us  500
#define C_500ms_us  1000
#define C_1000ms_us 2000

volatile bool btask_1ms, btask_2ms, btask_5ms,btask_10ms,btask_25ms,btask_50ms,task_100ms,btask_250ms,btask_500ms,btask_1000ms;

ESP8266Timer ITimer;

#define NUMBER_SERVO         2

typedef struct Servo{
  unsigned long ServoState; //where the pulse are. rise or fall
  unsigned long PluseWidth; //width between rise and fall
  unsigned long TimeSlice;  //TimeSLice number in a 20ms(0.5ms each slice). 0->0ms, 5->2.5ms. a perfect 90deg is 1.5ms. rise at 0, fall at 3
  unsigned char PinNum;
} Servo;

Servo myServo[NUMBER_SERVO];
Servo IsrServo[NUMBER_SERVO];
unsigned long CurrentServo;

unsigned long previous = 0;
//volatile bool pixymove=false;
volatile bool direction=0; //0 is left, 1 is right
volatile bool toggle=0;
volatile long pulse=0;
volatile long pulsecount=0;

#define INVALID   0
#define RISE_EDGE 1
#define FLAT_HIGH 2
#define FALL_EDGE 3
#define FLAT_LOW  4

static unsigned long TotalSlice,nextEdge;
void TimerHandler() //come every 0.5ms
{
  unsigned long nextISR;
  nextISR = ONE_SLICE_TIMING; //500us as default

  unsigned long CurrentSlice = TotalSlice % NUM_SLICE; 
  //TotalSlice++;
  ITimer.stopTimer();
  switch(IsrServo[CurrentServo].ServoState)
  {
    case RISE_EDGE:
      digitalWrite(IsrServo[CurrentServo].PinNum, 1);  //sent a rise edge
      IsrServo[CurrentServo].ServoState = FLAT_HIGH;   //state go fhigh
      IsrServo[CurrentServo].TimeSlice = CurrentSlice;
      if((IsrServo[CurrentServo].PluseWidth>=MIN_SLICE)&&(IsrServo[CurrentServo].PluseWidth < MAX_SLICE))//next edge falls in to a proper range
      {
        IsrServo[CurrentServo].ServoState = FALL_EDGE;
        nextISR = IsrServo[CurrentServo].PluseWidth;
      }
    break;
    case FLAT_HIGH:
      nextEdge = IsrServo[CurrentServo].PluseWidth - (CurrentSlice - IsrServo[CurrentServo].TimeSlice) *ONE_SLICE_TIMING;
      if((nextEdge>=MIN_SLICE) && (nextEdge < MAX_SLICE))//next edge falls in to a proper range
      {
        IsrServo[CurrentServo].ServoState = FALL_EDGE;
        nextISR = nextEdge;
      }
    break;
    case FALL_EDGE:
      digitalWrite(myServo[CurrentServo].PinNum, 0);  //sent a rise edge
      IsrServo[CurrentServo].ServoState = FLAT_LOW;   //state go fhigh
      nextISR = 2 * ONE_SLICE_TIMING - nextEdge;
      CurrentServo = (CurrentServo+1) % NUMBER_SERVO;//go next Servo
      if(CurrentServo != 0) {IsrServo[CurrentServo].ServoState = RISE_EDGE; }
    break;
    case FLAT_LOW:
      if(((CurrentSlice+ 1) % NUM_SLICE) == IsrServo[CurrentServo].TimeSlice)
      {
        IsrServo[CurrentServo].ServoState = RISE_EDGE;
        memcpy(IsrServo,myServo,sizeof(Servo)*NUMBER_SERVO);
      }
    break;
    default:
    break;
  }

  if((TotalSlice % C_1ms_us) == 0)   {btask_1ms = true;}
  if((TotalSlice % C_2ms_us) == 0)   {btask_2ms = true;}
  if((TotalSlice % C_5ms_us) == 0)   {btask_5ms = true;}  
  if((TotalSlice % C_10ms_us) == 0)  {btask_10ms = true;}
  if((TotalSlice % C_50ms_us) == 0)  {btask_50ms = true;}
  if((TotalSlice % C_250ms_us) == 0) {btask_250ms = true;}  
  if((TotalSlice % C_500ms_us) == 0) {btask_500ms = true;}
  if((TotalSlice % C_1000ms_us) == 0){btask_1000ms = true;}
  TotalSlice++; //keep accumulate counts of 0.5ms

//@@ a way of stop timer and restart in a different min interval
  ITimer.setInterval(nextISR, TimerHandler);  //10000 is a new interval
  ITimer.restartTimer();
}



/********************************************************************/
/* MQTT  MQTT  MQTT  MQTT  MQTT  MQTT  MQTT  MQTT  MQTT  MQTT  MQTT */
/********************************************************************/
#if(MQTT_SUPPORT)
#if !defined(ESP8266)
  #error This code is designed to run on ESP8266 and ESP8266-based boards! Please check your Tools->Board setting.
#endif
#include <ESP8266WiFi.h>
#include <PubSubClient.h>
#include <time.h>
#include <TZ.h>
#include <FS.h>
#include <LittleFS.h>
#include <CertStoreBearSSL.h>

// Update these with values suitable for your network.
const char* ssid = "SSID"; // Put network name
const char* password = "PASSWORD"; // Put network password
const char* mqtt_server = "mqtt_server"; // Put  MQTT broker address

// A single, global CertStore which can be used by all connections.
// Needs to stay live the entire time any of the WiFiClientBearSSLs
// are present.
BearSSL::CertStore certStore;

WiFiClientSecure espClient;
PubSubClient * client;
unsigned long lastMsg = 0;
#define MSG_BUFFER_SIZE (500)
char msg[MSG_BUFFER_SIZE];
int value = 0;

void setup_wifi() {
  delay(10);
  // We start by connecting to a WiFi network
  Serial.println();
  Serial.print("Connecting to ");
  Serial.println(ssid);

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);

  while (WiFi.status() != WL_CONNECTED) {
    delay(3000);
    Serial.print(".");
  }

  randomSeed(micros());

  Serial.println("");
  Serial.println("WiFi connected");
  Serial.println("IP address: ");
  Serial.println(WiFi.localIP());
}


void setDateTime() {
  // You can use your own timezone, but the exact time is not used at all.
  // Only the date is needed for validating the certificates.
  configTime(TZ_Etc_GMTm5, "pool.ntp.org", "time.nist.gov");

  Serial.print("Waiting for NTP time sync: ");
  time_t now = time(nullptr);
  while (now < 8 * 3600 * 2) {
    delay(100);
    Serial.print(".");
    now = time(nullptr);
  }
  Serial.println();

  struct tm timeinfo;
  gmtime_r(&now, &timeinfo);
  Serial.printf("%s %s", tzname[0], asctime(&timeinfo));
}


void callback(char* topic, byte* payload, unsigned int length) {
  Serial.print("Message arrived [");
  Serial.print(topic);
  Serial.print("] ");
  for (int i = 0; i < length; i++) {
    Serial.print((char)payload[i]);
  }
  Serial.println();

  switch(topic[0])
  {
    case 'T':
      digitalWrite(LED_BUILTIN, LOW); 
      delay(300);
    break;
    case 'R':
      digitalWrite(LED_BUILTIN, LOW); 
      delay(1000);
    break;
    default:
    break;
  }
  digitalWrite(LED_BUILTIN, HIGH); 
}

const char* MQTT_USER ="USERNAME"; // Replace with your username
const char* MQTT_PASS ="PASSWORD"; // Replace with your password

void reconnect() {
  // Loop until we’re reconnected
  while (!client->connected()) {
    Serial.print("Attempting MQTT connection…");
    String clientId = "ESP8266Exp";
    // Attempt to connect
    // Insert your password
    if (client->connect(clientId.c_str(), MQTT_USER, MQTT_PASS)) {
      Serial.println("connected");
      // Once connected, publish an announcement…
      client->publish("T", "hello world");
      // … and resubscribe
      client->subscribe("R");
    } else {
      Serial.print("failed, rc = ");
      Serial.print(client->state());
      Serial.println(" try again in 5 seconds");
      // Wait 5 seconds before retrying
      delay(5000);
    }
  }
}
#endif//MQTT_SUPPORT

// example of simple time scheduling, not interrupt based, polling based
#define NUMBER_SIMPLE_TIMERS  3
unsigned long CurrentTime;
unsigned long PreviousTime[NUMBER_SIMPLE_TIMERS];


void ReportJitter(void);
void DetectJitter(unsigned long actTime,  unsigned long rate);
void PIXY_TASK(void);
void PIXY_TASK_READ(void);
void PIXY_TASK_PROCESS(void);
void MQTT_TASK(void);





void setup() {

  pinMode(LED_BUILTIN, OUTPUT); // Initialize the LED_BUILTIN pin as an output
  pinMode(D0, OUTPUT); // 
  pinMode(D1, OUTPUT); // 
  pinMode(D2, OUTPUT); // 
  pinMode(D3, OUTPUT); //

//  analogWrite(D0, 512);  /* set initial 50% duty cycle */
  // When opening the Serial Monitor, select 9600 Baud
  Serial.begin(115200);

/********************************************************************/
/* PIXY  PIXY  PIXY  PIXY  PIXY  PIXY  PIXY  PIXY  PIXY  PIXY  PIXY */
/********************************************************************/
#if(PIXY_SUPPORT)
  SPI.pins(D5,D7,D6,D8);
  pixy.init();
#endif
/********************************************************************/
/* MQTT  MQTT  MQTT  MQTT  MQTT  MQTT  MQTT  MQTT  MQTT  MQTT  MQTT */
/********************************************************************/
#if(MQTT_SUPPORT)
  LittleFS.begin();
  setup_wifi();
  setDateTime();

  // you can use the insecure mode, when you want to avoid the certificates
  //espclient->setInsecure();

  int numCerts = certStore.initCertStore(LittleFS, PSTR("/certs.idx"), PSTR("/certs.ar"));
  Serial.printf("Number of CA certs read: %d\n", numCerts);
  if (numCerts == 0) {
    Serial.printf("No certs found. Did you run certs-from-mozilla.py and upload the LittleFS directory before running?\n");
    return; // Can't connect to anything w/o certs!
  }

  BearSSL::WiFiClientSecure *bear = new BearSSL::WiFiClientSecure();
  // Integrate the cert store with this connection
  bear->setCertStore(&certStore);

  client = new PubSubClient(*bear);

  client->setServer(mqtt_server, 8883);
  client->setCallback(callback);
#endif


/********************************************************************/
/* TIMER  TIMER  TIMER  TIMER  TIMER  TIMER  TIMER  TIMER  TIMER    */
/********************************************************************/
  if (ITimer.attachInterruptInterval(500, TimerHandler))//1ms
  {
    Serial.print(F("Starting  ITimer OK, millis() = ")); Serial.println(millis());
  }
  else
  {  
    Serial.println(F("Can't set ITimer. Select another freq. or timer"));
  }
  IsrServo[0].PinNum = myServo[0].PinNum = D2;
  IsrServo[1].PinNum = myServo[1].PinNum = D3;
  for(int i=0; i<NUMBER_SERVO; i++)
  {
    IsrServo[i].PluseWidth = myServo[i].PluseWidth = 1500;
    IsrServo[i].ServoState = myServo[i].ServoState = RISE_EDGE;
  }

}

const unsigned long CPlanedTime[NUMBER_SIMPLE_TIMERS] = {500,20000,2000000};
 long change;
 long dir = 1;

void loop() {


/********************************************************************/
/* EXAMPLE OF POLLING SIMPLE TIMER TO PLAN TASKS                    */
/********************************************************************/
  if(btask_1ms)
  {
    btask_1ms = false;
  }
  if(btask_2ms)
  {
    btask_2ms = false;
    if(pulsecount<pulse)
    {
    //Direction
    digitalWrite(D1, direction);
    Serial.println(direction);
    //Serial.println(pulse);
    //Pulse
    digitalWrite(D0, toggle);
    toggle=!toggle;

    pulsecount++;
    }
    else
    {
      pulsecount=0;
      //pulse=0;
    }
  }
  if(btask_5ms)
  {
    btask_5ms = false;
  }
  if(btask_10ms)
  {
    PIXY_TASK_READ();
    PIXY_TASK_PROCESS();
    Serial.print("1 second");


    btask_10ms = false;

    
  }
  if(btask_25ms)
  {
    btask_25ms = false;
  }
  if(btask_50ms)
  {
    if(pulse==0)
    {
      myServo[0].PluseWidth = 2500 + change;
      myServo[1].PluseWidth = 2500 - change;
      if(dir) {change+=50;}else{change-=50;};
      if(change == 750) {dir = 0;}
      if(change == -750) {dir = 1;}
    }
    btask_50ms = false;
  }
  if(btask_250ms)
  {
    btask_250ms = false;
  }  
  if(btask_1000ms)
  {
    MQTT_TASK();
    Serial.print("1 second");
    btask_1000ms = false;
  }
  }

void PIXY_TASK_READ(void)
{
  /********************************************************************/
  /* PIXY  PIXY  PIXY  PIXY  PIXY  PIXY  PIXY  PIXY  PIXY  PIXY  PIXY */
  /********************************************************************/
#if(PIXY_SUPPORT)
  pixy.ccc.getBlocks();
#endif
}

void PIXY_TASK_PROCESS(void)
{
  /********************************************************************/
  /* PIXY  PIXY  PIXY  PIXY  PIXY  PIXY  PIXY  PIXY  PIXY  PIXY  PIXY */
  /********************************************************************/
  #if(PIXY_SUPPORT)
  if (pixy.ccc.numBlocks)
  {
    //Serial.print("Detected ");
    Serial.println(pixy.ccc.numBlocks);
    for (int i=0; i<pixy.ccc.numBlocks; i++)
    {
      Serial.print("  block ");
      Serial.print(i);
      Serial.print(": ");
      pixy.ccc.blocks[i].print();

      if(pixy.ccc.blocks[i].m_signature==1)
      {
        if(pixy.ccc.blocks[i].m_x>250)
        {
          //pixymove=true;
          direction=1;
          pulse=20;
        }
        else if(pixy.ccc.blocks[i].m_x>200)
        {
          //pixymove=true;
          direction=1;
          pulse=10;
        }
        else if(pixy.ccc.blocks[i].m_x>176)
        {
          pulse=0;
          //pixymove=false;
        }
        else if(pixy.ccc.blocks[i].m_x>140)
        {
          pulse=0;
          //pixymove=false;
          
		     	// if(btask_2ms)
          // {
          //   digitalWrite(D0, LOW);
          // }
        }
        else if(pixy.ccc.blocks[i].m_x>116)
        {
          //pixymove=true;
          direction=0;
          pulse=10;
        }
        else if(pixy.ccc.blocks[i].m_x>66)
        {
          //pixymove=true;
          direction=0;
          pulse=20;
        }
        else
        {
          //pulse=0;
          //pixymove=false;
        }
      }
    }
  }
  #endif

}

void MQTT_TASK(void)
{
  /********************************************************************/
/* MQTT  MQTT  MQTT  MQTT  MQTT  MQTT  MQTT  MQTT  MQTT  MQTT  MQTT */
/********************************************************************/
#if(MQTT_SUPPORT)
  if (!client->connected()) {
    reconnect();
  }
  else
  {
    client->loop();

    unsigned long now = millis();
    if (now - lastMsg > 2000) {
      lastMsg = now;
      ++value;
      snprintf (msg, MSG_BUFFER_SIZE, "Hi #%ld", value);
      Serial.print("Publish message: ");
      Serial.println(msg);
      client->publish("T", msg);
      digitalWrite(LED_BUILTIN, HIGH); 
    }
  }
#endif//MQTT_SUPPORT
}