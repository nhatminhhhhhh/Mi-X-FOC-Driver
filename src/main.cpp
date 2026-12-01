#include <Arduino.h>
#include <SimpleFOC.h>

// ── Thông số động cơ ─────────────────────────────────────────────────────────
#define POLE_PAIRS      7
#define R_PHASE         0.20780126f      // Ohm   
#define L_PHASE         0.00008026f      // Henry 
#define KV_RATING       360.0f           // RPM/V 
const float Kt = 0.0253f;                // Nm/A (torque constant)

// ── Phần cứng ────────────────────────────────────────────────────────────────
MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C); 
BLDCMotor motor = BLDCMotor(POLE_PAIRS, R_PHASE, KV_RATING, L_PHASE, L_PHASE);
// PWM A: PA8
// PWM B: PA9
// PWM C: PA10
// Enable Gate: PB15
BLDCDriver3PWM driver = BLDCDriver3PWM(PA8, PA9, PA10, PB15);

// ── SAFETY CONFIG ────────────────────────────────────────────────────────────
const float MAX_CURRENT = 12.0f;                              // A
const float MAX_VOLTAGE = 12.0f;                             // V
const float INPUT_VOLTAGE = 21.0f;                            // V
const float MAX_TORQUE_Nm = MAX_CURRENT * Kt;                // Nm
const float MAX_VELOCITY_RAD_S = 80.0f;                      // rad/s

// ── CONTROL PARAMETERS ─────────────────────────────────────────────
float desired_angle = 0.0f;          // [rad]

// ── Commander ────────────────────────────────────────────────────────────────
Commander command = Commander(Serial);

static bool isCmdSentinel(char ch) {
  return ch == '\0' || ch == '\n' || ch == '\r';
}

// ── Lệnh A: desired_angle (đơn vị độ) ───────────────────────────────────────
void cmdDesiredAngle(char* cmd) {
  if (isCmdSentinel(cmd[0])) {
    Serial.print("desired_angle = ");
    Serial.print(desired_angle * 180.0f / PI, 2);
    Serial.println(" deg");
    return;
  }
  float deg = atof(cmd);
  desired_angle = deg * PI / 180.0f;
  Serial.print("desired_angle = ");
  Serial.print(deg, 2);
  Serial.println(" deg");
}

// ── Lệnh K: Position P (P_angle.P) ──────────────────────────────────────────
void cmdPosP(char* cmd) {
  if (isCmdSentinel(cmd[0])) {
    Serial.print("Pos P = ");
    Serial.print(motor.P_angle.P, 5);
    Serial.println(" 1/s");
    return;
  }
  motor.P_angle.P = atof(cmd);
  Serial.print("Pos P = ");
  Serial.print(motor.P_angle.P, 5);
  Serial.println(" 1/s");
}

// ── Lệnh L: Position I (P_angle.I) ──────────────────────────────────────────
void cmdPosI(char* cmd) {
  if (isCmdSentinel(cmd[0])) {
    Serial.print("Pos I = ");
    Serial.print(motor.P_angle.I, 5);
    Serial.println(" 1/s/s");
    return;
  }
  motor.P_angle.I = atof(cmd);
  Serial.print("Pos I = ");
  Serial.print(motor.P_angle.I, 5);
  Serial.println(" 1/s/s");
}

// ── Lệnh M: Position D (P_angle.D) ──────────────────────────────────────────
void cmdPosD(char* cmd) {
  if (isCmdSentinel(cmd[0])) {
    Serial.print("Pos D = ");
    Serial.print(motor.P_angle.D, 5);
    Serial.println(" s");
    return;
  }
  motor.P_angle.D = atof(cmd);
  Serial.print("Pos D = ");
  Serial.print(motor.P_angle.D, 5);
  Serial.println(" s");
}

// ── Lệnh J: Position output ramp (P_angle.output_ramp) ──────────────────────
void cmdPosRamp(char* cmd) {
  if (isCmdSentinel(cmd[0])) {
    Serial.print("Pos ramp = ");
    Serial.print(motor.P_angle.output_ramp, 5);
    Serial.println(" rad/s/s");
    return;
  }
  motor.P_angle.output_ramp = atof(cmd);
  Serial.print("Pos ramp = ");
  Serial.print(motor.P_angle.output_ramp, 5);
  Serial.println(" rad/s/s");
}

// ── Lệnh P: Velocity Kp ─────────────────────────────────────────────────────
void cmdKp(char* cmd) {
  if (isCmdSentinel(cmd[0])) {
    Serial.print("Kp = ");
    Serial.print(motor.PID_velocity.P, 5);
    Serial.println(" Nm/rad");
    return;
  }
  motor.PID_velocity.P = atof(cmd);
  Serial.print("Kp = ");
  Serial.print(motor.PID_velocity.P, 5);
  Serial.println(" Nm/rad");
}


// ── Lệnh I: Velocity Ki ─────────────────────────────────────────────────────
void cmdKi(char* cmd) {
  if (isCmdSentinel(cmd[0])) {
    Serial.print("Ki = ");
    Serial.print(motor.PID_velocity.I, 5);
    Serial.println(" Nm/rad");
    return;
  }
  motor.PID_velocity.I = atof(cmd);
  Serial.print("Ki = ");
  Serial.print(motor.PID_velocity.I, 5);
  Serial.println(" Nm/rad");
}

// ── Lệnh D: Velocity Kd ─────────────────────────────────────────────────────
void cmdKd(char* cmd) {
  if (isCmdSentinel(cmd[0])) {
    Serial.print("Kd = ");
    Serial.print(motor.PID_velocity.D, 5);
    Serial.println(" Nm*s/rad");
    return;
  }
  motor.PID_velocity.D = atof(cmd);
  Serial.print("Kd = ");
  Serial.print(motor.PID_velocity.D, 5);
  Serial.println(" Nm*s/rad");
}


// ── Lệnh O: Velocity output ramp ────────────────────────────────────────────
void cmdO(char* cmd) {
  if (isCmdSentinel(cmd[0])) {
    Serial.print("Output ramp = ");
    Serial.print(motor.PID_velocity.output_ramp, 5);
    Serial.println(" A/s");
    return;
  }
  motor.PID_velocity.output_ramp = atof(cmd);
  Serial.print("Output ramp = ");
  Serial.print(motor.PID_velocity.output_ramp, 5);
  Serial.println(" A/s");
}
// ── Lệnh S: in toàn bộ tham số hiện tại ──────────────────────────────────────
void cmdStatus(char* cmd) {
  Serial.println("───── Status ─────");
  Serial.print("desired_angle = "); Serial.print(desired_angle * 180.0f / PI, 2); Serial.println(" deg");
  Serial.print("current_angle = "); Serial.print(motor.shaft_angle * 180.0f / PI, 2); Serial.println(" deg");
  Serial.print("current_velocity = "); Serial.print(motor.shaft_velocity, 2); Serial.println(" rad/s");
  Serial.print("Pos P = "); Serial.println(motor.P_angle.P, 5);
  Serial.print("Pos I = "); Serial.println(motor.P_angle.I, 5);
  Serial.print("Pos D = "); Serial.println(motor.P_angle.D, 5);
  Serial.print("Pos ramp = "); Serial.println(motor.P_angle.output_ramp, 5);
  Serial.print("Kp  = "); Serial.println(motor.PID_velocity.P, 5);
  Serial.print("Ki  = "); Serial.println(motor.PID_velocity.I, 5);
  Serial.print("Kd  = "); Serial.println(motor.PID_velocity.D, 5);
  Serial.print("Output ramp = "); Serial.println(motor.PID_velocity.output_ramp, 5);
  Serial.print("MAX_CURRENT   = "); Serial.println(MAX_CURRENT, 5);
  Serial.print("MAX_TORQUE_Nm = "); Serial.println(MAX_TORQUE_Nm, 5);
  Serial.print("MAX_VOLTAGE   = "); Serial.println(MAX_VOLTAGE, 2);
  Serial.print("Kt            = "); Serial.println(Kt, 5);
  //Serial.print("Feed forward voltage = "); Serial.println(motor.feed_forward_voltage.q, 5);
  //Serial.print("Feed forward current = "); Serial.println(motor.feed_forward_current.q, 5);
  Serial.println("────────────────────────────────────");
}


void cmdHelp(char* cmd) {
  Serial.println(F("Commands:"));
  Serial.println(F("  A<deg>  - set desired angle (degrees)"));
  Serial.println(F("  K<val>  - set position P"));
  Serial.println(F("  L<val>  - set position I"));
  Serial.println(F("  M<val>  - set position D"));
  Serial.println(F("  J<val>  - set position output ramp"));
  Serial.println(F("  P<val>  - set velocity Kp"));
  Serial.println(F("  I<val>  - set velocity Ki"));
  Serial.println(F("  D<val>  - set velocity Kd"));
  Serial.println(F("  O<val>  - set velocity output ramp"));
  Serial.println(F("  S       - print status"));
  Serial.println(F("  H       - print help"));
}

// ── SETUP ────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && (millis() - t0 < 3000)) { }
  delay(2000);
  Serial.println(F("Starting..."));
  SimpleFOCDebug::enable(&Serial);
  motor.useMonitoring(Serial);

  // Khởi tạo driver
  driver.voltage_power_supply = INPUT_VOLTAGE;
  driver.voltage_limit = MAX_VOLTAGE;
  driver.pwm_frequency = 20000;
  if (driver.init())  Serial.println(F("Driver init success!"));
  else{
    Serial.println(F("Driver init failed!"));
    return;
  }
  motor.linkDriver(&driver);

  // Khởi tạo Wire
  Wire.setSDA(PB11);  // SDA
  Wire.setSCL(PB10);  // SCL
  Wire.setClock(400000); 
  Wire.begin();

  sensor.init(&Wire);
  motor.linkSensor(&sensor);

  // ── CẤU HÌNH ĐIỀU KHIỂN ────────────────────────────────────────────────────
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  //motor.controller = MotionControlType::velocity;
  motor.controller = MotionControlType::angle;
  //motor.controller = MotionControlType::angle_nocascade;
  motor.torque_controller = TorqueControlType::estimated_current;

  motor.PID_velocity.P = 0.8; 
  motor.PID_velocity.I = 0.0; 
  motor.PID_velocity.D = 0.0; 
  motor.PID_velocity.output_ramp = 1000.0; 

  motor.P_angle.P = 2.0;  
  motor.P_angle.I = 0.0;  
  motor.P_angle.D = 0.0; 
  motor.P_angle.output_ramp = 500.0; 
  motor.LPF_velocity.Tf = 0.01; // Lọc nhiễu cho đo vận tốc
  motor.LPF_angle.Tf = 0.01; // Lọc nhiễu cho đo góc

  // feed-forward
  //motor.feed_forward_current.q = 1.0;  // A
  //motor.feed_forward_voltage.q = 3.0;  // V

  // Giới hạn 
  motor.updateCurrentLimit(MAX_CURRENT);
  motor.updateVoltageLimit(MAX_VOLTAGE);
  motor.updateVelocityLimit(MAX_VELOCITY_RAD_S);
  motor.voltage_sensor_align = 3.0f;  // V, điện áp dùng để align sensor
  // ── KHỞI TẠO ───────────────────────────────────────────────────────────────
  motor.init();
  // Bỏ qua bước align tự động (đã biết từ calibration trước)
  //motor.sensor_direction = Direction::CW;
  //motor.sensor_direction = Direction::CCW;
  
  Serial.println(F("INIT FOC, STARTING..."));
  if(!motor.initFOC()) {
    Serial.println(F("INIT FOC,FAIL")); // intFOC() đã được kèm theo check kiểm tra align sensor
    Serial.println(F("FOC init failed!"));
    while(1);  // treo chương trình nếu initFOC() thất bại
  }
  Serial.println(F("INIT FOC,OK"));
  Serial.print(F("PID,"));
  //Serial.print(motor.P_angle.P, 6);
  Serial.print(motor.PID_velocity.P, 6);
  Serial.print(',');
  Serial.print(motor.PID_velocity.I, 6);
  Serial.print(',');
  Serial.print(motor.PID_velocity.D, 6);
  Serial.print(',');
  Serial.println(motor.PID_velocity.output_ramp, 6);
  // Đặt vị trí cân bằng ban đầu = vị trí hiện tại
  //desired_angle = motor.shaft_angle;
  motor.target = desired_angle;

  // ── COMMANDER ──────────────────────────────────────────────────────────────
  command.add('A', cmdDesiredAngle, "desired angle [deg]");
  command.add('K', cmdPosP,         "position P [1/s]");
  command.add('L', cmdPosI,         "position I [1/s/s]");
  command.add('M', cmdPosD,         "position D [s]");
  command.add('J', cmdPosRamp,      "position output ramp");
  command.add('P', cmdKp,           "velocity Kp");
  command.add('I', cmdKi,           "velocity Ki");
  command.add('D', cmdKd,           "velocity Kd");
  command.add('O', cmdO,            "velocity output ramp");
  command.add('S', cmdStatus,       "print status");
  command.add('H', cmdHelp,         "print help");

  Serial.println(F("Motor ready."));
  Serial.println(F("Commands:"));
  Serial.println(F("  A<deg>  - set desired angle (degrees)"));
  Serial.println(F("  K<val>  - set position P"));
  Serial.println(F("  L<val>  - set position I"));
  Serial.println(F("  M<val>  - set position D"));
  Serial.println(F("  J<val>  - set position output ramp"));
  Serial.println(F("  P<val>  - set velocity Kp"));
  Serial.println(F("  I<val>  - set velocity Ki"));
  Serial.println(F("  D<val>  - set velocity Kd"));
  Serial.println(F("  O<val>  - set velocity output ramp"));
  Serial.println(F("  S       - print status"));
  Serial.println(F("  H       - print help"));
  // Serial.println(F("  R       - reset fault / re-enable motor"));
}

// ── LOOP ───────────────────────────────────────────────────────────────────────
void loop() {
  motor.loopFOC();
  // user communication
  command.run();
  motor.move(desired_angle);

  static uint32_t last_print = 0;
  uint32_t now = millis();
  if (now - last_print >= 10) {
    last_print = now;
    Serial.print(F("DATA,"));
    Serial.print(now);
    Serial.print(',');
    Serial.print(desired_angle * 180.0f / PI, 5);
    Serial.print(',');
    Serial.print(motor.shaft_angle * 180.0f / PI, 5);
    Serial.print(',');
    Serial.print(motor.shaft_velocity_sp, 5);
    Serial.print(',');
    Serial.print(motor.shaft_velocity, 5);
    Serial.print(',');
    Serial.print(motor.current.q, 5);
    Serial.print(',');
    Serial.println(motor.current.d, 5);
  }
}
