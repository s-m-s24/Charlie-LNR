//Define los pines
#define sensorPin0 A1
#define sensorPin1 A2
#define sensorPin2 A3
#define sensorPin3 A4
#define sensorPin4 A5
#define MOTOR1_ADELANTE 6
#define MOTOR1_ATRAS 7
#define MOTOR2_ADELANTE 5
#define MOTOR2_ATRAS 3

//Define máquina de estados
#define ACORRER 10
#define ESPERA 11
#define LECTURA 12

int epa; //
int led = 000000000000000000000000000000000000000000000000001;

float kd = 0.8;   //Valor fijo para corrección proporcional --> se multiplica por el error
int eanterior;    //Error anterior para corrección integral: suma lo que no se va corrigiendo con el error actual
int sensoresactivo;
int button1 = 13;
int button2 = 14;
int lbase = 50;
int rbase = 50;
float lmotor;
float rmotor;
float kp = 2.5;
int e;
float pd;
float nosat;

int lectura_sensor0, lectura_sensor1, lectura_sensor2, lectura_sensor3, lectura_sensor4;
int sensor0, sensor1, sensor2, sensor3, sensor4;
int mitads0, mitads1, mitads2, mitads3, mitads4;

int estadoactual = ESPERA;

void setup() {
  Serial.begin(9600);
  pinMode(sensorPin0, INPUT);
  pinMode(sensorPin1, INPUT);
  pinMode(sensorPin2, INPUT);
  pinMode(sensorPin3, INPUT);
  pinMode(sensorPin4, INPUT);
  pinMode(button1, INPUT_PULLUP);
    pinMode(button2, INPUT_PULLUP);
      pinMode(led, OUTPUT);
  pinMode(MOTOR1_ADELANTE, OUTPUT);
  pinMode(MOTOR1_ATRAS, OUTPUT);
  pinMode(MOTOR2_ADELANTE, OUTPUT);
  pinMode(MOTOR2_ATRAS, OUTPUT);
  digitalWrite(9, HIGH);
  digitalWrite(4, HIGH);
  digitalWrite(MOTOR1_ATRAS, LOW);
  digitalWrite(MOTOR2_ATRAS, LOW);
}


void loop() {


    switch (estadoactual) {
      case ESPERA:
  if (digitalRead(button1) == LOW) {
    estadoactual =  LECTURA;
  }
    if (digitalRead(button2) == LOW) {
      digitalWrite(led,HIGH);
    estadoactual =  ACORRER;
  }
  break;
  case LECTURA:
    if (digitalRead(button1) == LOW) {
    analogWrite(MOTOR1_ADELANTE, LOW);
    digitalWrite(MOTOR1_ATRAS, LOW);
    analogWrite(MOTOR2_ADELANTE, LOW);
    digitalWrite(MOTOR2_ATRAS, LOW);
    calibrarSensores();  // Se llama a la función de calibración
    }
    else{
      estadoactual = ESPERA;
    }
    break;
case ACORRER:
  lecturasensores();
  analdig(lectura_sensor0, lectura_sensor1, lectura_sensor2, lectura_sensor3, lectura_sensor4);
  e = calcularerror();
  pd = calcularpd(e);


  rmotor = rbase - pd;
  lmotor = lbase + pd;


  Serial.print("   e  ");
  Serial.print(e);
  Serial.print("   lmotor  ");
  Serial.print(lmotor);
  Serial.print("   rmotor  ");
  Serial.print(rmotor);
  Serial.print("   pd  ");
  Serial.println(pd);
  motor(lmotor, rmotor);
  estadoactual =  ACORRER;
  break;
}
}




int calcularerror() {
  sensoresactivo = sensor0 + sensor1 + sensor2 + sensor3 + sensor4;


  if (sensoresactivo == 0) {
    e = 0;
  } else {
    e = ((sensor0 * 2000 + sensor1 * 1000 + sensor2 * 0 + sensor3 * -1000 + sensor4 * -2000) / sensoresactivo);
  }


  return e;
}


void lecturasensores() {
  lectura_sensor0 = analogRead(sensorPin0);
  lectura_sensor1 = analogRead(sensorPin1);
  lectura_sensor2 = analogRead(sensorPin2);
  lectura_sensor3 = analogRead(sensorPin3);
  lectura_sensor4 = analogRead(sensorPin4);
}


void analdig(int lec0, int lec1, int lec2, int lec3, int lec4) {
  if (lec1 < mitads1) {
    sensor1 = 1;
  } else {
    sensor1 = 0;
  }


  sensor2 = 0; // Suponiendo que el sensor 2 siempre está en 0.


  if (lec3 < mitads3) {
    sensor3 = 1;
  } else {
    sensor3 = 0;
  }


  if (lec4 < mitads4) {
    sensor4 = 1;
  } else {
    sensor4 = 0;
  }


  if (lec0 < mitads0) {
    sensor0 = 1;
  } else {
    sensor0 = 0;
  }
}


float calcularpd(int e) {
  float l = kp * e;
  epa = e - eanterior;
  epa = epa * kd;
  nosat = 2000 * kp;
  l = l + epa;
  eanterior = e;
  l = constrain(l, -nosat, nosat);
  return map(l, -nosat, nosat, -rbase + 25, rbase - 25);
}


void motor(float lmotor, float rmotor) {
  analogWrite(MOTOR2_ADELANTE, lmotor);
  analogWrite(MOTOR1_ADELANTE, rmotor);
}


void calibrarSensores() {
  int sensorCount = 5;
  int maxVal[sensorCount] = {0};
  int minVal[sensorCount] = {1023};
  int readings[sensorCount] = {0};


  unsigned long startTime = millis();
  while (millis() - startTime < 2000) {  // Calibrar durante 2 segundos
    readings[0] = analogRead(sensorPin0);
    readings[1] = analogRead(sensorPin1);
    readings[2] = analogRead(sensorPin2);
    readings[3] = analogRead(sensorPin3);
    readings[4] = analogRead(sensorPin4);


    for (int i = 0; i < sensorCount; i++) {
      if (readings[i] > maxVal[i]) maxVal[i] = readings[i];
      if (readings[i] < minVal[i]) minVal[i] = readings[i];
    }
    delay(10);  // Pequeña demora para reducir el ruido en las lecturas
  }


  mitads0 = (maxVal[0] + minVal[0]) / 2;
  mitads1 = (maxVal[1] + minVal[1]) / 2;
  mitads2 = (maxVal[2] + minVal[2]) / 2;
  mitads3 = (maxVal[3] + minVal[3]) / 2;
  mitads4 = (maxVal[4] + minVal[4]) / 2;


  Serial.println("Calibración completada:");
  Serial.print("mitads0: "); Serial.println(mitads0);
  Serial.print("mitads1: "); Serial.println(mitads1);
  Serial.print("mitads2: "); Serial.println(mitads2);
  Serial.print("mitads3: "); Serial.println(mitads3);
  Serial.print("mitads4: "); Serial.println(mitads4);
}
