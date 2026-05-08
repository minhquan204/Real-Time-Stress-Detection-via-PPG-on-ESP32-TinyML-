#include <WESAD-Stress-Detection-PPG_inferencing.h>
#include "MAX30105.h"
#include <Wire.h>

MAX30105 sensor;

#define FS         64      // MAX30102 dùng 64Hz
#define WIN_SIZE   320     // 5 giây x 64Hz
#define LED_STRESS 2
#define LED_NORMAL 4
#define THRESHOLD  0.40f

float ppg_buf[WIN_SIZE];
float features[12];

float hp_in=0, hp_out=0, lp_val=0;
float filter_ppg(float x) {
  float hp = 0.952f*(hp_out+x-hp_in); hp_in=x; hp_out=hp;
  lp_val = lp_val+0.44f*(hp-lp_val);
  return lp_val;
}

bool extract_features(float* buf, int n, float* out) {
  float mean=0;
  for(int i=0;i<n;i++) mean+=buf[i];
  mean/=n;

  int min_dist=(int)(0.33f*FS), peaks[60], np=0, last=-min_dist;
  for(int i=1;i<n-1;i++) {
    if(buf[i]>buf[i-1]&&buf[i]>buf[i+1]&&buf[i]>mean&&(i-last)>=min_dist) {
      peaks[np++]=i; last=i; if(np>=60) break;
    }
  }
  if(np<3) return false;

  float rr[59]; int nr=np-1;
  for(int i=0;i<nr;i++) rr[i]=(peaks[i+1]-peaks[i])*1000.0f/FS;

  float s=0; for(int i=0;i<nr;i++) s+=rr[i];
  float mean_rr=s/nr;

  float v=0; for(int i=0;i<nr;i++) v+=(rr[i]-mean_rr)*(rr[i]-mean_rr);
  float sdnn=(nr>1)?sqrtf(v/(nr-1)):0;

  float sq=0; int nn50=0;
  for(int i=0;i<nr-1;i++){float d=rr[i+1]-rr[i];sq+=d*d;if(fabsf(d)>50)nn50++;}
  float rmssd=(nr>1)?sqrtf(sq/(nr-1)):0;
  float pnn50=(nr>1)?(nn50*100.0f/(nr-1)):0;

  float hs=0,hs2=0;
  for(int i=0;i<nr;i++){float hr=60000.0f/rr[i];hs+=hr;hs2+=hr*hr;}
  float hr_mean=hs/nr, hr_var=hs2/nr-hr_mean*hr_mean;
  float hr_std=(hr_var>0)?sqrtf(hr_var):0;

  float bsum=0,bmin=buf[0],bmax=buf[0];
  for(int i=0;i<n;i++){bsum+=buf[i];if(buf[i]<bmin)bmin=buf[i];if(buf[i]>bmax)bmax=buf[i];}
  float mean_bvp=bsum/n,bv=0,sk=0,ku=0;
  for(int i=0;i<n;i++){float d=buf[i]-mean_bvp;bv+=d*d;sk+=d*d*d;ku+=d*d*d*d;}
  float std_bvp=sqrtf(bv/n);
  float skew_bvp=(std_bvp>1e-6f)?sk/(n*powf(std_bvp,3)):0;
  float kurt_bvp=(std_bvp>1e-6f)?ku/(n*powf(std_bvp,4))-3.0f:0;

  float sorted[WIN_SIZE]; memcpy(sorted,buf,n*sizeof(float));
  for(int gap=n/2;gap>0;gap/=2)
    for(int i=gap;i<n;i++){float tmp=sorted[i];int j=i;
      while(j>=gap&&sorted[j-gap]>tmp){sorted[j]=sorted[j-gap];j-=gap;}sorted[j]=tmp;}
  float iqr_bvp=sorted[(int)(n*0.75f)]-sorted[(int)(n*0.25f)];

  out[0]=mean_rr; out[1]=sdnn;     out[2]=rmssd;    out[3]=pnn50;
  out[4]=hr_mean; out[5]=hr_std;   out[6]=mean_bvp; out[7]=std_bvp;
  out[8]=skew_bvp;out[9]=kurt_bvp; out[10]=bmax-bmin;out[11]=iqr_bvp;
  return true;
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_STRESS, OUTPUT);
  pinMode(LED_NORMAL, OUTPUT);

  for(int i=0;i<3;i++){
    digitalWrite(LED_STRESS,HIGH); digitalWrite(LED_NORMAL,HIGH); delay(200);
    digitalWrite(LED_STRESS,LOW);  digitalWrite(LED_NORMAL,LOW);  delay(200);
  }

  Wire.begin(21, 22);
  if(!sensor.begin(Wire, I2C_SPEED_FAST)){
    Serial.println("LOI: Khong thay MAX30102! Kiem tra day SDA=21 SCL=22 VCC=3.3V");
    while(true){
      digitalWrite(LED_STRESS,HIGH); delay(300);
      digitalWrite(LED_STRESS,LOW);  delay(300);
    }
  }

  // setup(ledBrightness, sampleAverage, ledMode, sampleRate, pulseWidth, adcRange)
  sensor.setup(60, 1, 2, 100, 411, 4096);
  sensor.setPulseAmplitudeRed(60);
  sensor.setPulseAmplitudeIR(60);

  Serial.println("===================================");
  Serial.println("  MAX30102 OK - Dat ngon tay len...");
  Serial.println("===================================");
  digitalWrite(LED_NORMAL,HIGH); delay(1000); digitalWrite(LED_NORMAL,LOW);
}

void loop() {
  Serial.println("\n--- Thu thap 5 giay (320 mau @ 64Hz) ---");

  for(int i=0; i<WIN_SIZE; i++){
    unsigned long t = micros();
    // Chờ có dữ liệu mới từ sensor
    while(!sensor.check()) {}
    float raw = (float)sensor.getIR();
    ppg_buf[i] = filter_ppg(raw);
    // Đợi đủ 1/64 giây
    while(micros()-t < 15625) {}
  }

  if(!extract_features(ppg_buf, WIN_SIZE, features)){
    Serial.println("CANH BAO: Chua du dinh - giu ngon tay yen hon");
    digitalWrite(LED_STRESS,LOW); digitalWrite(LED_NORMAL,LOW);
    delay(500); return;
  }

  Serial.printf("HR: %.0f BPM | SDNN: %.1f ms | RMSSD: %.1f ms\n",
                features[4], features[1], features[2]);

  signal_t sig;
  numpy::signal_from_buffer(features, EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE, &sig);
  ei_impulse_result_t result = {0};
  run_classifier(&sig, &result, false);

  float p_stress = result.classification[1].value;
  float p_normal = result.classification[0].value;

  Serial.printf("Stress: %.1f%%  |  Normal: %.1f%%\n",
                p_stress*100, p_normal*100);

  if(p_stress > THRESHOLD){
    Serial.println(">>> STRESS <<<");
    digitalWrite(LED_STRESS,HIGH); digitalWrite(LED_NORMAL,LOW);
  } else {
    Serial.println("    NORMAL");
    digitalWrite(LED_STRESS,LOW);  digitalWrite(LED_NORMAL,HIGH);
  }
}