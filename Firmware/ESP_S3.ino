// Spider Bot firmware: SunFounder gait adapted for ESP32-S3 Super Mini + PCA9685 + BLE JSON
// Gait geometry and motion sequences based on the user's latest SunFounder code.
// Hardware: ESP32-S3 Super Mini, PCA9685 at 0x40, 12 servos, SDA=8, SCL=9.
// IMPORTANT: Servo limits must be calibrated mechanically before walking.
// Directional-button interface: Forward/Backward/Left/Right repeat while held; STOP on release.
// Repeated movement writes are coalesced to avoid queue flooding.
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <ArduinoJson.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <WiFi.h>
#include <WebServer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <string.h>

Adafruit_PWMServoDriver pwm(0x40);
#define SDA_PIN 8
#define SCL_PIN 9
#define BLE_DEVICE_NAME "SpiderBot"
#define SERVICE_UUID "7b6a0001-8f2d-4c9a-a3b1-5e7d9f100001"
#define RX_CHARACTERISTIC "7b6a0002-8f2d-4c9a-a3b1-5e7d9f100001"
#define TX_CHARACTERISTIC "7b6a0003-8f2d-4c9a-a3b1-5e7d9f100001"
#define SERVOMIN 110
#define SERVOMAX 510
#define KEEP 255
#define PI 3.1415926
#define SERVO_UPDATE_MS 20
#define MOTION_TIMEOUT_MS 5000

// Wi-Fi Access Point settings. Connect your laptop to this network.
#define WIFI_AP_SSID "SpiderBot_AP"
#define WIFI_AP_PASSWORD "SpiderBot123" // Minimum 8 characters
#define API_PORT 80
WebServer server(API_PORT);

BLECharacteristic *txCharacteristic = nullptr;
bool deviceConnected = false;
// Shared between BLE callback task and main loop.
volatile bool stopRequested = false;
volatile bool robotBusy = false;
volatile bool movementCommandQueued = false; // Coalesce repeated held-button movement commands
bool poseUnknown = false; // raw servo test invalidates Cartesian pose tracking
String controlMode = "manual";

void initializePoseModel();

struct ApiCommand {
  char payload[240];
};

QueueHandle_t commandQueue = nullptr;

int lastPulse[12] = {-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1};

float angleToPulse(float angle) {
  angle = constrain(angle, 0.0f, 180.0f);
  int a = (int)(angle + 0.5f);
  return map(a, 0, 180, SERVOMIN, SERVOMAX);
}

void writeServo(int leg, int joint, float angle) {
  int ch = leg * 3 + joint;
  int pulse = (int)angleToPulse(angle);

  if (pulse != lastPulse[ch]) {
    pwm.setPWM(ch, 0, pulse);
    lastPulse[ch] = pulse;
  }
}

// Original SunFounder robot geometry
const float length_a = 55;
const float length_b = 77.5;
const float length_c = 27.5;
const float length_side = 71;

const float z_absolute = -28;
const float z_default = -50;
const float z_up = -30;
const float z_boot = z_absolute;

const float x_default = 62;
const float x_offset = 0;

const float y_start = 0;
const float y_step = 40;
const float y_default = x_default;

float site_now[4][3];
float site_expect[4][3];
float temp_speed[4][3];

float move_speed = 1;
float speed_multiple = 1;

const float spot_turn_speed = 4;
const float leg_move_speed = 8;
const float body_move_speed = 3;
const float stand_seat_speed = 1;

int rest_counter = 0;

const float temp_a = sqrt(pow(2*x_default+length_side,2)+pow(y_step,2));
const float temp_b = 2*(y_start+y_step)+length_side;
const float temp_c = sqrt(pow(2*x_default+length_side,2)+pow(2*y_start+y_step+length_side,2));

const float temp_alpha = acos(
  constrain(
    (pow(temp_a,2)+pow(temp_b,2)-pow(temp_c,2))/(2*temp_a*temp_b),
    -1.0f,
    1.0f
  )
);

const float turn_x1 = (temp_a-length_side)/2;
const float turn_y1 = y_start+y_step/2;
const float turn_x0 = turn_x1-temp_b*cos(temp_alpha);
const float turn_y0 = temp_b*sin(temp_alpha)-turn_y1-length_side;

void cartesian_to_polar(float &alpha,float &beta,float &gamma,float x,float y,float z) {
  float w=(x>=0?1:-1)*sqrt(x*x+y*y);
  float v=w-length_c;

  float argA=(length_a*length_a-length_b*length_b+v*v+z*z)/
             (2*length_a*sqrt(v*v+z*z));

  float argB=(length_a*length_a+length_b*length_b-v*v-z*z)/
             (2*length_a*length_b);

  alpha=atan2(z,v)+acos(constrain(argA,-1.0f,1.0f));
  beta=acos(constrain(argB,-1.0f,1.0f));
  gamma=(w>=0)?atan2(y,x):atan2(-y,-x);

  alpha=alpha/PI*180;
  beta=beta/PI*180;
  gamma=gamma/PI*180;
}

void polar_to_servo(int leg,float alpha,float beta,float gamma) {
  if(leg==0) {
    alpha=90-alpha;
    gamma+=90;
  }
  else if(leg==1) {
    alpha+=90;
    beta=180-beta;
    gamma=90-gamma;
  }
  else if(leg==2) {
    alpha+=90;
    beta=180-beta;
    gamma=90-gamma;
  }
  else if(leg==3) {
    alpha=90-alpha;
    gamma+=90;
  }

  writeServo(leg,0,alpha);
  writeServo(leg,1,beta);
  writeServo(leg,2,gamma);
}

bool servo_service() {
  bool allReached=true;
  float alpha,beta,gamma;

  for(int i=0;i<4;i++) {
    for(int j=0;j<3;j++) {
      float delta=site_expect[i][j]-site_now[i][j];

      if(fabsf(delta)>=fabsf(temp_speed[i][j]) && fabsf(delta)>0.0001f) {
        site_now[i][j]+=temp_speed[i][j];
        allReached=false;
      }
      else {
        site_now[i][j]=site_expect[i][j];
      }
    }

    cartesian_to_polar(
      alpha,beta,gamma,
      site_now[i][0],site_now[i][1],site_now[i][2]
    );

    polar_to_servo(i,alpha,beta,gamma);
  }

  return allReached;
}

void set_site(int leg,float x,float y,float z) {
  float dx=0,dy=0,dz=0;

  if(x!=KEEP) dx=x-site_now[leg][0];
  if(y!=KEEP) dy=y-site_now[leg][1];
  if(z!=KEEP) dz=z-site_now[leg][2];

  float len=sqrt(dx*dx+dy*dy+dz*dz);

  if(len<0.0001f) {
    temp_speed[leg][0]=temp_speed[leg][1]=temp_speed[leg][2]=0;
  }
  else {
    temp_speed[leg][0]=dx/len*move_speed*speed_multiple;
    temp_speed[leg][1]=dy/len*move_speed*speed_multiple;
    temp_speed[leg][2]=dz/len*move_speed*speed_multiple;
  }

  if(x!=KEEP) site_expect[leg][0]=x;
  if(y!=KEEP) site_expect[leg][1]=y;
  if(z!=KEEP) site_expect[leg][2]=z;
}

bool wait_all_reach() {
  uint32_t start=millis(), lastUpdate=0;

  while((uint32_t)(millis()-start)<MOTION_TIMEOUT_MS) {
    // Service web requests during blocking gait phases so STOP remains responsive.
    server.handleClient();
    if(stopRequested) return false;

    if(millis()-lastUpdate>=SERVO_UPDATE_MS) {
      lastUpdate=millis();
      if(servo_service()) return true;
    }

    delay(1);
  }

  Serial.println("WARN: movement timeout; aborting gait phase");
  return false;
}

void sit(void) {
  move_speed = stand_seat_speed;

  for(int leg=0;leg<4;leg++) {
    set_site(leg, KEEP, KEEP, z_boot);
  }

  if(!wait_all_reach()) return;
}

void stand(void) {
  move_speed = stand_seat_speed;

  for(int leg=0;leg<4;leg++) {
    set_site(leg, KEEP, KEEP, z_default);
  }

  if(!wait_all_reach()) return;
}

// Turn left
void turn_left(unsigned int step) {
  move_speed = spot_turn_speed;

  while(step-- > 0) {
    if(site_now[3][1] == y_start) {
      set_site(3,x_default+x_offset,y_start,z_up);
      if(!wait_all_reach()) return;

      set_site(0,turn_x1-x_offset,turn_y1,z_default);
      set_site(1,turn_x0-x_offset,turn_y0,z_default);
      set_site(2,turn_x1+x_offset,turn_y1,z_default);
      set_site(3,turn_x0+x_offset,turn_y0,z_up);
      if(!wait_all_reach()) return;

      set_site(3,turn_x0+x_offset,turn_y0,z_default);
      if(!wait_all_reach()) return;

      set_site(0,turn_x1+x_offset,turn_y1,z_default);
      set_site(1,turn_x0+x_offset,turn_y0,z_default);
      set_site(2,turn_x1-x_offset,turn_y1,z_default);
      set_site(3,turn_x0-x_offset,turn_y0,z_default);
      if(!wait_all_reach()) return;

      set_site(1,turn_x0+x_offset,turn_y0,z_up);
      if(!wait_all_reach()) return;

      set_site(0,x_default+x_offset,y_start,z_default);
      set_site(1,x_default+x_offset,y_start,z_up);
      set_site(2,x_default-x_offset,y_start+y_step,z_default);
      set_site(3,x_default-x_offset,y_start+y_step,z_default);
      if(!wait_all_reach()) return;

      set_site(1,x_default+x_offset,y_start,z_default);
      if(!wait_all_reach()) return;
    }
    else {
      set_site(0,x_default+x_offset,y_start,z_up);
      if(!wait_all_reach()) return;

      set_site(0,turn_x0+x_offset,turn_y0,z_up);
      set_site(1,turn_x1+x_offset,turn_y1,z_default);
      set_site(2,turn_x0-x_offset,turn_y0,z_default);
      set_site(3,turn_x1-x_offset,turn_y1,z_default);
      if(!wait_all_reach()) return;

      set_site(0,turn_x0+x_offset,turn_y0,z_default);
      if(!wait_all_reach()) return;

      set_site(0,turn_x0-x_offset,turn_y0,z_default);
      set_site(1,turn_x1-x_offset,turn_y1,z_default);
      set_site(2,turn_x0+x_offset,turn_y0,z_default);
      set_site(3,turn_x1+x_offset,turn_y1,z_default);
      if(!wait_all_reach()) return;

      set_site(2,turn_x0+x_offset,turn_y0,z_up);
      if(!wait_all_reach()) return;

      set_site(0,x_default-x_offset,y_start+y_step,z_default);
      set_site(1,x_default-x_offset,y_start+y_step,z_default);
      set_site(2,x_default+x_offset,y_start,z_up);
      set_site(3,x_default+x_offset,y_start,z_default);
      if(!wait_all_reach()) return;

      set_site(2,x_default+x_offset,y_start,z_default);
      if(!wait_all_reach()) return;
    }
  }
}

void turn_right(unsigned int step)
{
  move_speed = spot_turn_speed;

  while(step-- > 0) {
    if(site_now[2][1] == y_start) {
      set_site(2,x_default+x_offset,y_start,z_up);
      if(!wait_all_reach()) return;

      set_site(0,turn_x0-x_offset,turn_y0,z_default);
      set_site(1,turn_x1-x_offset,turn_y1,z_default);
      set_site(2,turn_x0+x_offset,turn_y0,z_up);
      set_site(3,turn_x1+x_offset,turn_y1,z_default);
      if(!wait_all_reach()) return;

      set_site(2,turn_x0+x_offset,turn_y0,z_default);
      if(!wait_all_reach()) return;

      set_site(0,turn_x0+x_offset,turn_y0,z_default);
      set_site(1,turn_x1+x_offset,turn_y1,z_default);
      set_site(2,turn_x0-x_offset,turn_y0,z_default);
      set_site(3,turn_x1-x_offset,turn_y1,z_default);
      if(!wait_all_reach()) return;

      set_site(0,turn_x0+x_offset,turn_y0,z_up);
      if(!wait_all_reach()) return;

      set_site(0,x_default+x_offset,y_start,z_up);
      set_site(1,x_default+x_offset,y_start,z_default);
      set_site(2,x_default-x_offset,y_start+y_step,z_default);
      set_site(3,x_default-x_offset,y_start+y_step,z_default);
      if(!wait_all_reach()) return;

      set_site(0,x_default+x_offset,y_start,z_default);
      if(!wait_all_reach()) return;
    }
    else {
      set_site(1,x_default+x_offset,y_start,z_up);
      if(!wait_all_reach()) return;

      set_site(0,turn_x1+x_offset,turn_y1,z_default);
      set_site(1,turn_x0+x_offset,turn_y0,z_up);
      set_site(2,turn_x1-x_offset,turn_y1,z_default);
      set_site(3,turn_x0-x_offset,turn_y0,z_default);
      if(!wait_all_reach()) return;

      set_site(1,turn_x0+x_offset,turn_y0,z_default);
      if(!wait_all_reach()) return;

      set_site(0,turn_x1-x_offset,turn_y1,z_default);
      set_site(1,turn_x0-x_offset,turn_y0,z_default);
      set_site(2,turn_x1+x_offset,turn_y1,z_default);
      set_site(3,turn_x0+x_offset,turn_y0,z_default);
      if(!wait_all_reach()) return;

      set_site(3,turn_x0+x_offset,turn_y0,z_up);
      if(!wait_all_reach()) return;

      set_site(0,x_default-x_offset,y_start+y_step,z_default);
      set_site(1,x_default-x_offset,y_start+y_step,z_default);
      set_site(2,x_default+x_offset,y_start,z_default);
      set_site(3,x_default+x_offset,y_start,z_up);
      if(!wait_all_reach()) return;

      set_site(3,x_default+x_offset,y_start,z_default);
      if(!wait_all_reach()) return;
    }
  }
}

// Forward walking
void step_forward(unsigned int step)
{
  move_speed = leg_move_speed;

  while(step-- > 0) {
    if(site_now[2][1] == y_start) {
      set_site(2,x_default+x_offset,y_start,z_up);
      if(!wait_all_reach()) return;

      set_site(2,x_default+x_offset,y_start+2*y_step,z_up);
      if(!wait_all_reach()) return;

      set_site(2,x_default+x_offset,y_start+2*y_step,z_default);
      if(!wait_all_reach()) return;

      move_speed = body_move_speed;

      set_site(0,x_default+x_offset,y_start,z_default);
      set_site(1,x_default+x_offset,y_start+2*y_step,z_default);
      set_site(2,x_default-x_offset,y_start+y_step,z_default);
      set_site(3,x_default-x_offset,y_start+y_step,z_default);
      if(!wait_all_reach()) return;

      move_speed = leg_move_speed;

      set_site(1,x_default+x_offset,y_start+2*y_step,z_up);
      if(!wait_all_reach()) return;

      set_site(1,x_default+x_offset,y_start,z_up);
      if(!wait_all_reach()) return;

      set_site(1,x_default+x_offset,y_start,z_default);
      if(!wait_all_reach()) return;
    }
    else {
      set_site(0,x_default+x_offset,y_start,z_up);
      if(!wait_all_reach()) return;

      set_site(0,x_default+x_offset,y_start+2*y_step,z_up);
      if(!wait_all_reach()) return;

      set_site(0,x_default+x_offset,y_start+2*y_step,z_default);
      if(!wait_all_reach()) return;

      move_speed = body_move_speed;

      set_site(0,x_default-x_offset,y_start+y_step,z_default);
      set_site(1,x_default-x_offset,y_start+y_step,z_default);
      set_site(2,x_default+x_offset,y_start,z_default);
      set_site(3,x_default+x_offset,y_start+2*y_step,z_default);
      if(!wait_all_reach()) return;

      move_speed = leg_move_speed;

      set_site(3,x_default+x_offset,y_start+2*y_step,z_up);
      if(!wait_all_reach()) return;

      set_site(3,x_default+x_offset,y_start,z_up);
      if(!wait_all_reach()) return;

      set_site(3,x_default+x_offset,y_start,z_default);
      if(!wait_all_reach()) return;
    }
  }
}

// Backward walking
void step_back(unsigned int step)
{
  move_speed = leg_move_speed;

  while(step-- > 0) {
    if(site_now[3][1] == y_start) {
      set_site(3,x_default+x_offset,y_start,z_up);
      if(!wait_all_reach()) return;

      set_site(3,x_default+x_offset,y_start+2*y_step,z_up);
      if(!wait_all_reach()) return;

      set_site(3,x_default+x_offset,y_start+2*y_step,z_default);
      if(!wait_all_reach()) return;

      move_speed = body_move_speed;

      set_site(0,x_default+x_offset,y_start+2*y_step,z_default);
      set_site(1,x_default+x_offset,y_start,z_default);
      set_site(2,x_default-x_offset,y_start+y_step,z_default);
      set_site(3,x_default-x_offset,y_start+y_step,z_default);
      if(!wait_all_reach()) return;

      move_speed = leg_move_speed;

      set_site(0,x_default+x_offset,y_start+2*y_step,z_up);
      if(!wait_all_reach()) return;

      set_site(0,x_default+x_offset,y_start,z_up);
      if(!wait_all_reach()) return;

      set_site(0,x_default+x_offset,y_start,z_default);
      if(!wait_all_reach()) return;
    }
    else {
      set_site(1,x_default+x_offset,y_start,z_up);
      if(!wait_all_reach()) return;

      set_site(1,x_default+x_offset,y_start+2*y_step,z_up);
      if(!wait_all_reach()) return;

      set_site(1,x_default+x_offset,y_start+2*y_step,z_default);
      if(!wait_all_reach()) return;

      move_speed = body_move_speed;

      set_site(0,x_default-x_offset,y_start+y_step,z_default);
      set_site(1,x_default-x_offset,y_start+y_step,z_default);
      set_site(2,x_default+x_offset,y_start+2*y_step,z_default);
      set_site(3,x_default+x_offset,y_start,z_default);
      if(!wait_all_reach()) return;

      move_speed = leg_move_speed;

      set_site(2,x_default+x_offset,y_start+2*y_step,z_up);
      if(!wait_all_reach()) return;

      set_site(2,x_default+x_offset,y_start,z_up);
      if(!wait_all_reach()) return;

      set_site(2,x_default+x_offset,y_start,z_default);
      if(!wait_all_reach()) return;
    }
  }
}

// Body movement left
void body_left(int i)
{
  set_site(0,site_now[0][0]+i,KEEP,KEEP);
  set_site(1,site_now[1][0]+i,KEEP,KEEP);
  set_site(2,site_now[2][0]-i,KEEP,KEEP);
  set_site(3,site_now[3][0]-i,KEEP,KEEP);

  if(!wait_all_reach()) return;
}

// Body movement right
void body_right(int i)
{
  set_site(0,site_now[0][0]-i,KEEP,KEEP);
  set_site(1,site_now[1][0]-i,KEEP,KEEP);
  set_site(2,site_now[2][0]+i,KEEP,KEEP);
  set_site(3,site_now[3][0]+i,KEEP,KEEP);

  if(!wait_all_reach()) return;
}

// Hand wave
void hand_wave(int i)
{
  float x_tmp;
  float y_tmp;
  float z_tmp;

  move_speed=1;

  if(site_now[3][1]==y_start) {
    body_right(15);

    x_tmp=site_now[2][0];
    y_tmp=site_now[2][1];
    z_tmp=site_now[2][2];

    move_speed=body_move_speed;

    for(int j=0;j<i;j++) {
      set_site(2,turn_x1,turn_y1,50);
      if(!wait_all_reach()) return;

      set_site(2,turn_x0,turn_y0,50);
      if(!wait_all_reach()) return;
    }

    set_site(2,x_tmp,y_tmp,z_tmp);
    if(!wait_all_reach()) return;

    move_speed=1;
    body_left(15);
  }
  else {
    body_left(15);

    x_tmp=site_now[0][0];
    y_tmp=site_now[0][1];
    z_tmp=site_now[0][2];

    move_speed=body_move_speed;

    for(int j=0;j<i;j++) {
      set_site(0,turn_x1,turn_y1,50);
      if(!wait_all_reach()) return;

      set_site(0,turn_x0,turn_y0,50);
      if(!wait_all_reach()) return;
    }

    set_site(0,x_tmp,y_tmp,z_tmp);
    if(!wait_all_reach()) return;

    move_speed=1;
    body_right(15);
  }
}

// Hand shake
void hand_shake(int i)
{
  float x_tmp;
  float y_tmp;
  float z_tmp;

  move_speed=1;

  if(site_now[3][1]==y_start) {
    body_right(15);

    x_tmp=site_now[2][0];
    y_tmp=site_now[2][1];
    z_tmp=site_now[2][2];

    move_speed=body_move_speed;

    for(int j=0;j<i;j++) {
      set_site(2,x_default-30,y_start+2*y_step,55);
      if(!wait_all_reach()) return;

      set_site(2,x_default-30,y_start+2*y_step,10);
      if(!wait_all_reach()) return;
    }

    set_site(2,x_tmp,y_tmp,z_tmp);
    if(!wait_all_reach()) return;

    move_speed=1;
    body_left(15);
  }
  else {
    body_left(15);

    x_tmp=site_now[0][0];
    y_tmp=site_now[0][1];
    z_tmp=site_now[0][2];

    move_speed=body_move_speed;

    for(int j=0;j<i;j++) {
      set_site(0,x_default-30,y_start+2*y_step,55);
      if(!wait_all_reach()) return;

      set_site(0,x_default-30,y_start+2*y_step,10);
      if(!wait_all_reach()) return;
    }

    set_site(0,x_tmp,y_tmp,z_tmp);
    if(!wait_all_reach()) return;

    move_speed=1;
    body_right(15);
  }
}

// Head up
void head_up(int i)
{
  set_site(0,KEEP,KEEP,site_now[0][2]-i);
  set_site(1,KEEP,KEEP,site_now[1][2]+i);
  set_site(2,KEEP,KEEP,site_now[2][2]-i);
  set_site(3,KEEP,KEEP,site_now[3][2]+i);

  if(!wait_all_reach()) return;
}

// Head down
void head_down(int i)
{
  set_site(0,KEEP,KEEP,site_now[0][2]+i);
  set_site(1,KEEP,KEEP,site_now[1][2]-i);
  set_site(2,KEEP,KEEP,site_now[2][2]+i);
  set_site(3,KEEP,KEEP,site_now[3][2]-i);

  if(!wait_all_reach()) return;
}

// Dance
void body_dance(int i)
{
  float x_tmp;
  float y_tmp;
  float z_tmp;

  float body_dance_speed=2;

  sit();
  move_speed=1;

  set_site(0,x_default,y_default,KEEP);
  set_site(1,x_default,y_default,KEEP);
  set_site(2,x_default,y_default,KEEP);
  set_site(3,x_default,y_default,KEEP);

  if(!wait_all_reach()) return;

  set_site(0,x_default,y_default,z_default-20);
  set_site(1,x_default,y_default,z_default-20);
  set_site(2,x_default,y_default,z_default-20);
  set_site(3,x_default,y_default,z_default-20);

  if(!wait_all_reach()) return;

  move_speed=body_dance_speed;
  head_up(30);

  for(int j=0;j<i;j++) {
    if(j>i/4)
      move_speed=body_dance_speed*2;

    if(j>i/2)
      move_speed=body_dance_speed*3;

    set_site(0,KEEP,y_default-20,KEEP);
    set_site(1,KEEP,y_default+20,KEEP);
    set_site(2,KEEP,y_default-20,KEEP);
    set_site(3,KEEP,y_default+20,KEEP);

    if(!wait_all_reach()) return;

    set_site(0,KEEP,y_default+20,KEEP);
    set_site(1,KEEP,y_default-20,KEEP);
    set_site(2,KEEP,y_default+20,KEEP);
    set_site(3,KEEP,y_default-20,KEEP);

    if(!wait_all_reach()) return;
  }

  move_speed=body_dance_speed;
  head_down(30);
}

// Directional commands from the button controller.
bool isDirectionalAction(const char *action) {
  return strcmp(action, "forward") == 0 ||
         strcmp(action, "backward") == 0 ||
         strcmp(action, "turn_left") == 0 ||
         strcmp(action, "turn_right") == 0;
}

// BLE callbacks and JSON command API
class SpiderServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *s) override {
    deviceConnected=true;
    Serial.println("BLE connected");
  }

  void onDisconnect(BLEServer *s) override {
    deviceConnected = false;
    stopRequested = true;
    Serial.println("BLE disconnected; stop requested");
    BLEDevice::startAdvertising();
  }
};

class SpiderRxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) override {
    String value = characteristic->getValue();
    if (value.length() == 0) return;

    Serial.print("BLE RX: ");
    Serial.println(value);

    StaticJsonDocument<256> test;
    if (deserializeJson(test, value.c_str())) {
      Serial.println("BLE RX rejected: invalid JSON");
      return;
    }

    const char *action = test["action"] | "";
    ApiCommand cmd;
    size_t len = value.length();
    if (len >= sizeof(cmd.payload)) {
      Serial.println("BLE RX rejected: command too long");
      return;
    }

    memcpy(cmd.payload, value.c_str(), len);
    cmd.payload[len] = '\0';

    if (strcmp(action, "stop") == 0) {
      stopRequested = true;
      movementCommandQueued = false;
      if (commandQueue != nullptr) xQueueReset(commandQueue);
      Serial.println("STOP requested immediately");
      // Active movement reports interruption when it exits; queue STOP only if idle.
      if (!robotBusy) {
        if (!commandQueue || xQueueSend(commandQueue, &cmd, 0) != pdTRUE)
          Serial.println("STOP could not be queued");
      }
      return;
    }


    // A held directional button repeats BLE writes. Keep at most one pending
    // directional command so repeats cannot flood the queue while a gait is running.
    bool directional = isDirectionalAction(action);
    if (directional && movementCommandQueued) {
      Serial.println("BLE directional repeat coalesced");
      return;
    }

    if (directional) movementCommandQueued = true;
    if (!commandQueue || xQueueSend(commandQueue, &cmd, 0) != pdTRUE) {
      if (directional) movementCommandQueued = false;
      Serial.println("BLE RX error: command queue full");
    } else {
      Serial.println("BLE command queued");
    }
  }
};
void sendApiResponse(int id,const char*status,const char*action,const char*message)
{
  StaticJsonDocument<384> response;

  response["device"]="spider_bot";
  response["id"]=id;
  response["status"]=status;
  response["action"]=action;
  response["message"]=message;
  response["mode"]=controlMode;

  String out;
  serializeJson(response,out);
  Serial.println(out);

  if(deviceConnected && txCharacteristic) {
    txCharacteristic->setValue(out.c_str());
    txCharacteristic->notify();
  }
}

void setupBLE()
{
  BLEDevice::init(BLE_DEVICE_NAME);
  BLEDevice::setMTU(247);

  BLEServer *server=BLEDevice::createServer();
  server->setCallbacks(new SpiderServerCallbacks());

  BLEService *service=server->createService(SERVICE_UUID);

  txCharacteristic=service->createCharacteristic(
    TX_CHARACTERISTIC,
    BLECharacteristic::PROPERTY_NOTIFY
  );

  txCharacteristic->addDescriptor(new BLE2902());

  BLECharacteristic *rx=service->createCharacteristic(
    RX_CHARACTERISTIC,
    BLECharacteristic::PROPERTY_WRITE |
    BLECharacteristic::PROPERTY_WRITE_NR
  );

  rx->setCallbacks(new SpiderRxCallbacks());

  service->start();

  BLEAdvertising *adv=BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);

  BLEDevice::startAdvertising();

  Serial.println("BLE ready: SpiderBot");
}

// ---- Wi-Fi HTTP API (web controller) ----
void addCorsHeaders() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
  server.sendHeader("Access-Control-Max-Age", "600");
}

void sendHttpText(int code, const String &message) {
  addCorsHeaders();
  server.send(code, "text/plain", message);
}

void sendHttpJson(int code, const String &json) {
  addCorsHeaders();
  server.send(code, "application/json", json);
}

bool enqueueHttpAction(const char *action, int speed = -1, int steps = 1) {
  if (!commandQueue) return false;
  StaticJsonDocument<256> doc;
  doc["device"] = "spider_bot";
  doc["action"] = action;
  doc["source"] = controlMode;
  doc["id"] = millis() % 100000;
  doc["parameters"]["steps"] = steps;
  if (speed >= 1 && speed <= 10) doc["parameters"]["speed"] = speed;
  ApiCommand cmd;
  size_t n = serializeJson(doc, cmd.payload, sizeof(cmd.payload));
  if (n == 0 || n >= sizeof(cmd.payload)) return false;
  if (isDirectionalAction(action)) {
    if (movementCommandQueued) return true; // repeated hold request: coalesce
    movementCommandQueued = true;
  }
  if (xQueueSend(commandQueue, &cmd, 0) != pdTRUE) {
    if (isDirectionalAction(action)) movementCommandQueued = false;
    return false;
  }
  return true;
}
void handleApiStatus() {
  StaticJsonDocument<192> doc;
  doc["device"] = "spider_bot";
  doc["connected"] = true;
  doc["busy"] = robotBusy;
  doc["stopped"] = stopRequested;
  doc["mode"] = controlMode;
  doc["wifi"] = WiFi.softAPIP().toString();
  String out;
  serializeJson(doc, out);
  sendHttpJson(200, out);
}
void handleApiMove() {
  String direction = server.arg("direction");
  direction.toLowerCase();
  const char *action = nullptr;
  if (direction == "forward") action = "forward";
  else if (direction == "backward" || direction == "back") action = "backward";
  else if (direction == "left" || direction == "turn_left") action = "turn_left";
  else if (direction == "right" || direction == "turn_right") action = "turn_right";
  if (!action) { sendHttpText(400, "Invalid direction"); return; }
  if (enqueueHttpAction(action)) sendHttpText(200, "Movement command accepted");
  else sendHttpText(503, "Command queue busy");
}
void handleApiStop() {
  // Immediate interrupt: don't wait for the command queue or current gait phase.
  stopRequested = true;
  movementCommandQueued = false;
  if (commandQueue) xQueueReset(commandQueue);
  for (int leg = 0; leg < 4; leg++)
    for (int joint = 0; joint < 3; joint++)
      site_expect[leg][joint] = site_now[leg][joint];
  sendHttpText(200, "STOP requested");
}
void handleApiAction() {
  String name = server.arg("name");
  name.toLowerCase();
  const char *action = name.c_str();
  const char *allowed[] = {"stand", "sit", "wave", "shake", "dance", "reset"};
  bool valid = false;
  for (const char *a : allowed) if (name == a) valid = true;
  if (!valid) { sendHttpText(400, "Unsupported action"); return; }
  if (enqueueHttpAction(action)) sendHttpText(200, "Action accepted");
  else sendHttpText(503, "Command queue busy");
}
void handleApiSpeed() {
  int percent = server.arg("value").toInt();
  if (percent < 1 || percent > 100) { sendHttpText(400, "Speed must be 1-100"); return; }
  // Convert HTML percentage (1-100) to the existing 0.5x-2.0x gait multiplier.
  int level = 1 + ((percent - 1) * 9 + 49) / 99;
  speed_multiple = 0.5f + (level - 1) * (1.5f / 9.0f);
  sendHttpText(200, "Speed updated");
}
void handleApiServo() {
  int angle = server.arg("angle").toInt();
  if (angle != 90) { sendHttpText(400, "Only angle=90 is currently supported"); return; }
  if (enqueueHttpAction("all_servos_90")) sendHttpText(200, "Servo test accepted");
  else sendHttpText(503, "Command queue busy");
}
void handleOptions() {
  addCorsHeaders();
  server.send(204, "text/plain", "");
}
void setupWiFiAPI() {
  WiFi.mode(WIFI_AP);
  bool started = WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD);
  if (!started) {
    Serial.println("Wi-Fi AP start FAILED");
    return;
  }
  Serial.print("Wi-Fi AP started. SSID: "); Serial.println(WIFI_AP_SSID);
  Serial.print("AP IP: "); Serial.println(WiFi.softAPIP());

  server.on("/status", HTTP_GET, handleApiStatus);
  server.on("/move", HTTP_GET, handleApiMove);
  server.on("/stop", HTTP_GET, handleApiStop);
  server.on("/action", HTTP_GET, handleApiAction);
  server.on("/speed", HTTP_GET, handleApiSpeed);
  server.on("/servo", HTTP_GET, handleApiServo);
  server.onNotFound([]() {
    if (server.method() == HTTP_OPTIONS) { handleOptions(); return; }
    sendHttpText(404, "Endpoint not found");
  });
  server.begin();
  Serial.println("HTTP API ready on port 80");
}


void processApiCommand(const char *payload)
{
  StaticJsonDocument<256> doc;

  if (deserializeJson(doc, payload)) {
    sendApiResponse(0, "error", "unknown", "Invalid JSON");
    return;
  }

  const char *device = doc["device"] | "";
  const char *action = doc["action"] | "";
  const char *source = doc["source"] | "manual";
  int id = doc["id"] | 0;

  Serial.print("PROCESS: action=");
  Serial.print(action);
  Serial.print(" id=");
  Serial.println(id);

  if (strcmp(device, "spider_bot") != 0) {
    sendApiResponse(id, "error", action, "Invalid device");
    return;
  }

  if (!action[0]) {
    sendApiResponse(id, "error", "unknown", "Missing action");
    return;
  }

  // STOP
  if (strcmp(action, "stop") == 0) {
    stopRequested = true;

    for (int leg = 0; leg < 4; leg++)
      for (int j = 0; j < 3; j++)
        site_expect[leg][j] = site_now[leg][j];

    sendApiResponse(id, "stopped", action, "Movement interrupted");
    return;
  }

  // Mode command
  if (strcmp(action, "set_mode") == 0) {
    const char *mode = doc["parameters"]["mode"] | "";

    if (strcmp(mode, "manual") != 0 &&
        strcmp(mode, "autonomous") != 0) {
      sendApiResponse(id, "error", action, "Invalid mode");
      return;
    }

    controlMode = mode;
    sendApiResponse(id, "success", action, "Mode changed");
    return;
  }

  // Status
  if (strcmp(action, "get_status") == 0) {
    sendApiResponse(
      id,
      "success",
      action,
      robotBusy ? "Robot busy" : "Robot idle"
    );
    return;
  }

  // Only manual control
  if (strcmp(source, controlMode.c_str()) != 0) {
    sendApiResponse(id, "rejected", action, "Inactive command source");
    return;
  }

  // SPEED: Website slider range 1–10
  if (strcmp(action, "set_speed") == 0) {
    int speed = doc["parameters"]["speed"] | 5;

    if (speed < 1 || speed > 10) {
      sendApiResponse(id, "error", action, "Speed must be 1-10");
      return;
    }

    // Bounded speed multiplier: 0.5x to 2.0x
    speed_multiple = 0.5f + (speed - 1) * (1.5f / 9.0f);

    sendApiResponse(id, "success", action, "Speed updated");
    return;
  }

  // Recovery commands are allowed while stopped; other actions are blocked.
  bool isRecoveryAction =
      strcmp(action, "stand") == 0 ||
      strcmp(action, "sit") == 0 ||
      strcmp(action, "reset") == 0;

  // The directional-button controller uses STOP on release. A fresh direction
  // command intentionally resumes gait after that STOP; recovery postures remain
  // available as before.
  if (isDirectionalAction(action)) {
    stopRequested = false;
  }

  if (stopRequested && !isRecoveryAction) {
    sendApiResponse(id, "rejected", action, "Robot is stopped; use STAND, SIT, or RESET to recover");
    return;
  }


  // Raw all-servo test invalidates the Cartesian pose model.
  if (poseUnknown && !isRecoveryAction) {
    sendApiResponse(id, "rejected", action, "Pose unknown; use RESET, STAND, or SIT first");
    return;
  }


  // Read movement repetitions
  int steps = doc["parameters"]["steps"] | 1;

  if (steps < 1 || steps > 10) {
    sendApiResponse(id, "error", action, "Steps must be 1-10");
    return;
  }

  // Directional commands may also carry speed from the joystick
  if (doc["parameters"]["speed"].is<int>()) {
    int speed = doc["parameters"]["speed"];

    if (speed >= 1 && speed <= 10) {
      speed_multiple = 0.5f + (speed - 1) * (1.5f / 9.0f);
    }
  }

  robotBusy = true;

  // Movement and posture commands
  if (strcmp(action, "forward") == 0)
    step_forward(steps);

  else if (strcmp(action, "backward") == 0)
    step_back(steps);

  else if (strcmp(action, "turn_left") == 0)
    turn_left(steps);

  else if (strcmp(action, "turn_right") == 0)
    turn_right(steps);

  else if (strcmp(action, "stand") == 0) {
    stopRequested = false;
    if (poseUnknown) initializePoseModel();
    poseUnknown = false;
    stand();
  }

  else if (strcmp(action, "sit") == 0) {
    stopRequested = false;
    if (poseUnknown) initializePoseModel();
    poseUnknown = false;
    sit();
  }

  else if (strcmp(action, "wave") == 0)
    hand_wave(steps);

  else if (strcmp(action, "shake") == 0)
    hand_shake(steps);

  else if (strcmp(action, "dance") == 0)
    body_dance(steps);

  // RESET: return to standing posture
  else if (strcmp(action, "reset") == 0) {
    stopRequested = false;
    if (poseUnknown) initializePoseModel();
    poseUnknown = false;
    stand();
  }

  // ALL SERVOS 90 DEGREES
  else if (strcmp(action, "all_servos_90") == 0) {
    stopRequested = false;
    poseUnknown = true; // raw joint angles cannot be represented by current Cartesian state

    for (int leg = 0; leg < 4; leg++) {
      for (int joint = 0; joint < 3; joint++) {
        writeServo(leg, joint, 90);
      }
    }

    sendApiResponse(id, "completed", action, "All servos at 90 degrees; use RESET/STAND/SIT before gait commands");
    robotBusy = false;
    return;
  }

  else {
    robotBusy = false;
    sendApiResponse(id, "error", action, "Unsupported action");
    return;
  }

  robotBusy = false;

  if (stopRequested) {
    for (int leg = 0; leg < 4; leg++)
      for (int j = 0; j < 3; j++)
        site_expect[leg][j] = site_now[leg][j];

    sendApiResponse(id, "stopped", action, "Movement interrupted");
  }
  else {
    sendApiResponse(id, "completed", action, "Movement completed");
  }
}

void initializePoseModel() {
  // Reset internal foot coordinates to the known boot pose.
  // Called during setup and after the raw all-servos-90 diagnostic.
  for (int leg = 0; leg < 4; leg++) {
    site_now[leg][0] = x_default + (leg < 2 ? -x_offset : x_offset);
    site_now[leg][1] = (leg < 2) ? y_start + y_step : y_start;
    site_now[leg][2] = z_boot;
    site_expect[leg][0] = site_now[leg][0];
    site_expect[leg][1] = site_now[leg][1];
    site_expect[leg][2] = site_now[leg][2];
    temp_speed[leg][0] = temp_speed[leg][1] = temp_speed[leg][2] = 0;
  }

  for (int leg = 0; leg < 4; leg++) {
    float a, b, c;
    cartesian_to_polar(a, b, c,
      site_now[leg][0], site_now[leg][1], site_now[leg][2]);
    polar_to_servo(leg, a, b, c);
  }
}


void setup()
{
  Serial.begin(115200);
  delay(300);

  Wire.begin(SDA_PIN, SCL_PIN);
  Serial.println("I2C initialized: SDA 8, SCL 9");
  pwm.begin();
  pwm.setPWMFreq(50);
  delay(20);

  commandQueue=xQueueCreate(12,sizeof(ApiCommand));

  if(!commandQueue) {
    Serial.println("Queue allocation failed");
    while(true) delay(1000);
  }

  // Initialize Cartesian model and write the known boot pose.
  initializePoseModel();

  setupBLE(); // BLE retained as a backup control method
  setupWiFiAPI();


  Serial.println("Spider Bot ready. Robot is initialized in boot pose.");
}

void loop()
{
  server.handleClient();
  ApiCommand command;

  if (commandQueue != nullptr)
  {
    if (xQueueReceive(commandQueue, &command, pdMS_TO_TICKS(20)) == pdTRUE)
    {
      Serial.println("QUEUE: command dequeued");
      StaticJsonDocument<256> queuedDoc;
      if (!deserializeJson(queuedDoc, command.payload)) {
        const char *queuedAction = queuedDoc["action"] | "";
      }
      processApiCommand(command.payload);
      // Clear held-direction coalescing only after the current command has finished.
      StaticJsonDocument<256> finishedDoc;
      if (!deserializeJson(finishedDoc, command.payload)) {
        const char *finishedAction = finishedDoc["action"] | "";
        if (isDirectionalAction(finishedAction)) movementCommandQueued = false;
      }
    }
  }
}