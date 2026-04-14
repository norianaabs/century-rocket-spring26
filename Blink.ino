/*
  Blink
*/

// the setup function runs once when you press reset or power the board
void setup() {
  Serial.begin(9600);
  pinMode(18, OUTPUT);
  pinMode(20, OUTPUT);
}

void loop(){
  unsigned short reading = analogRead(A0);

  Serial.println(String(millis()) + "\t" + String(reading));
  if (reading > 200) {
    digitalWrite(18, HIGH);
    delay(500);
    digitalWrite(18, LOW);
    delay(500);
     digitalWrite(20, HIGH);
    delay(500);
    digitalWrite(20, LOW);
    delay(500);
    }
  else {
    digitalWrite(18, HIGH);
    digitalWrite(20, HIGH);  
    }
delay(1000);
}