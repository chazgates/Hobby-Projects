// pi_mecanum_client.cpp
// Raspberry Pi host for ESP32-S3 mecanum rover (DRV8874 build)
//
// What this program does
// ----------------------
// 1) Opens a UART to the ESP32 (default /dev/serial0 @ 1,000,000 baud).
// 2) Sends velocity commands in the format the ESP32 expects:
//       SET_VXY,<vx>,<vy>,<omega>\n
//    (vx, vy in m/s; omega in rad/s; body frame: +vx forward, +vy right, +omega CCW)
// 3) Parses ESP32 telemetry lines with header "TLM," whose fields are:
//       TLM, ts_ms,
//           cmd_vx, cmd_vy, cmd_omega,
//           act_vx, act_vy, act_omega,
//           w1, w2, w3, w4,            (motor % setpoints; not used here)
//           enc1, enc2, enc3, enc4,    (cumulative encoder counts)
//           enabled
// 4) Uses **encoder deltas** to compute odometry (vx, vy, wz) and integrate pose (x, y, theta).
//    This gives encoder-based control for "move forward by distance" and "turn in place."
//
// Usage examples
// --------------
//   ./pi_mecanum_client --forward 2.0
//   ./pi_mecanum_client --turn 90
//   ./pi_mecanum_client --teleop
// Options:
//   --port /dev/serial0   --baud 1000000
//   --vmax 0.4 --amax 0.6 --wmax 1.5 --alphamax 2.5
//   --ticks 600           (encoder ticks per wheel revolution)
//   --r 0.065 --lx 0.14 --ly 0.14  (geometry)
//   --use-actual          (use act_vx/act_vy/act_omega from telemetry instead of encoders)
//
// Notes
// -----
// - This file intentionally matches the ESP32 Arduino code you approved (no "SET_VXYW", no "TLM2").
// - Odometry assumes all four encoders have consistent sign with the kinematic equations below.
// - If your ESP32 firmware later adds currents/battery in a second line, this parser will ignore it gracefully.

#include <termios.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/select.h>
#include <sys/ioctl.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <iostream>
#include <sstream>
#include <cmath>
#include <chrono>

// ===============================
// Config defaults (CLI overridable)
// ===============================
struct Config {
  const char* port = "/dev/serial0";
  int   baud      = 1000000;
  double vmax     = 0.35;   // m/s (linear profile limit)
  double amax     = 0.60;   // m/s^2 (linear accel)
  double wmax     = 1.50;   // rad/s (angular profile limit)
  double alphamax = 2.50;   // rad/s^2 (angular accel)
  int    ticksPerRev = 600; // encoder ticks per wheel revolution (set to your encoder)
  double R = 0.065;         // wheel radius (m)
  double Lx = 0.14;         // half front-back distance (m)
  double Ly = 0.14;         // half left-right distance (m)
  bool   useActual = false; // if true, use telemetry act_vx/vy/wz instead of encoder odom
} CFG;

// ===============================
// Telemetry structure (parsed from "TLM,..." line)
// ===============================
struct Telemetry {
  uint32_t ts_ms = 0;

  // Commands echoed by ESP32 (not used by control here)
  double cmd_vx=0, cmd_vy=0, cmd_omega=0;

  // "Actual" values reported by ESP32 firmware
  double act_vx=0, act_vy=0, act_omega=0;

  // Wheel setpoint percents (not used for control)
  int w_pct[4] {0,0,0,0};

  // Cumulative encoder counts (monotonic-ish; delta between lines matters)
  long long enc[4] {0,0,0,0};

  // Enabled flag from ESP32 (1=enabled, 0=disabled)
  int enabled=0;

  bool valid=false;
};

// ===============================
// UART helpers
// ===============================
static int open_uart(const char* dev, int baud) {
  int fd = ::open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) return -1;

  termios tio{};
  if (tcgetattr(fd, &tio) != 0) { ::close(fd); return -1; }
  cfmakeraw(&tio);

  // Map to supported speeds
  speed_t spd = B115200;
#ifdef B1000000
  if (baud == 1000000) spd = B1000000;
#else
  if (baud == 1000000) spd = B115200; // best-effort if 1M not available
#endif
#ifdef B921600
  if (baud == 921600) spd = B921600;
#endif
  if (baud == 115200) spd = B115200;

  cfsetispeed(&tio, spd);
  cfsetospeed(&tio, spd);
  tio.c_cflag |= (CLOCAL | CREAD);
  tio.c_cc[VMIN]  = 0;
  tio.c_cc[VTIME] = 0;

  if (tcsetattr(fd, TCSANOW, &tio) != 0) { ::close(fd); return -1; }
  int flags = fcntl(fd, F_GETFL);
  fcntl(fd, F_SETFL, flags & ~O_NONBLOCK); // make read() blocking for line reads
  return fd;
}

static void write_line(int fd, const std::string& s){
  std::string line = s;
  if (line.empty() || line.back()!='\n') line.push_back('\n');
  ::write(fd, line.data(), line.size());
}

static bool poll_readable(int fd, int timeout_ms){
  fd_set rfds; FD_ZERO(&rfds); FD_SET(fd, &rfds);
  timeval tv{ timeout_ms/1000, (timeout_ms%1000)*1000 };
  int r = select(fd+1, &rfds, nullptr, nullptr, &tv);
  return (r > 0) && FD_ISSET(fd, &rfds);
}

static bool read_line(int fd, std::string& out, int timeout_ms=50){
  out.clear();
  char c;
  while (true) {
    if (!poll_readable(fd, timeout_ms)) return false;
    ssize_t n = ::read(fd, &c, 1);
    if (n==1) {
      if (c=='\n') return true;
      if (c!='\r') out.push_back(c);
      if (out.size()>512) { out.clear(); return false; }
    }
  }
}

// ===============================
// Parsing helpers
// ===============================
static std::vector<std::string> splitCSV(const std::string& s){
  std::vector<std::string> v; v.reserve(24);
  std::stringstream ss(s); std::string t;
  while (std::getline(ss, t, ',')) v.push_back(t);
  return v;
}

// Parse the ESP32 "TLM, ..." line into Telemetry
static bool parse_TLM(const std::string& line, Telemetry& t){
  if (line.rfind("TLM,",0)!=0) return false;
  auto tok = splitCSV(line);
  // Expect exactly 17 fields (index 0..16):
  //  0  TLM
  //  1  ts_ms
  //  2  cmd_vx      5 act_vx
  //  3  cmd_vy      6 act_vy
  //  4  cmd_omega   7 act_omega
  //  8..11  w1..w4 (%)
  //  12..15 enc1..enc4 (cumulative counts)
  //  16 enabled (0/1)
  if (tok.size() < 17) return false;
  try {
    t.ts_ms     = std::stoul(tok[1]);
    t.cmd_vx    = std::stod(tok[2]);
    t.cmd_vy    = std::stod(tok[3]);
    t.cmd_omega = std::stod(tok[4]);
    t.act_vx    = std::stod(tok[5]);
    t.act_vy    = std::stod(tok[6]);
    t.act_omega = std::stod(tok[7]);
    t.w_pct[0]  = std::stoi(tok[8]);
    t.w_pct[1]  = std::stoi(tok[9]);
    t.w_pct[2]  = std::stoi(tok[10]);
    t.w_pct[3]  = std::stoi(tok[11]);
    t.enc[0]    = std::stoll(tok[12]);
    t.enc[1]    = std::stoll(tok[13]);
    t.enc[2]    = std::stoll(tok[14]);
    t.enc[3]    = std::stoll(tok[15]);
    t.enabled   = std::stoi(tok[16]);
    t.valid     = true;
    return true;
  } catch (...) { return false; }
}

// ===============================
// Command helpers (to ESP32)
// ===============================
static void send_set_vxy(int fd, double vx, double vy, double omega){
  char buf[128];
  int n = std::snprintf(buf, sizeof(buf), "SET_VXY,%.6f,%.6f,%.6f\n", vx, vy, omega);
  ::write(fd, buf, n);
}

static void send_stop(int fd){
  write_line(fd, "STOP");
}

// ===============================
// Trapezoid profile helper
// ===============================
static double trap_next_v(double v, double vmax, double a, double dist_rem, double dt){
  double d_stop = (v*v) / (2.0*a);
  if (dist_rem <= d_stop) {
    v -= a*dt;
  } else if (v < vmax) {
    v += a*dt;
  }
  if (v >  vmax) v = vmax;
  if (v < -vmax) v = -vmax;
  if (dist_rem <= 0 && v > 0) v = 0;
  return v;
}

// ===============================
// Odometry (from encoder deltas)
// ===============================
// Convert wheel encoder delta counts -> wheel angular velocities (rad/s),
// then mecanum forward kinematics to (vx, vy, wz).
//
// Wheel order (matches ESP32 kinematics):
//   0=FL, 1=FR, 2=RL, 3=RR
//
// Body-frame velocities from wheel angular rates (standard X-config):
//   vx = (R/4)*(wFL + wFR + wRL + wRR)
//   vy = (R/4)*(-wFL + wFR + wRL - wRR)
//   wz = (R/(4*(Lx+Ly)))*(-wFL + wFR - wRL + wRR)
//
struct Odom {
  // Integrated pose (meters, radians)
  double x=0, y=0, theta=0;

  // Last encoder counts (to compute deltas)
  long long enc_prev[4] {0,0,0,0};
  bool have_prev = false;
};

static void encoders_to_body(
  const long long enc[4], Odom& od, double dt,
  double& vx, double& vy, double& wz)
{
  const double ticksPerRev = CFG.ticksPerRev;
  const double twoPi = 2.0 * M_PI;

  long long de[4];
  if (!od.have_prev) {
    for (int i=0;i<4;i++) { od.enc_prev[i] = enc[i]; }
    od.have_prev = true;
    vx=vy=wz=0;
    return;
  }
  for (int i=0;i<4;i++) de[i] = enc[i] - od.enc_prev[i];

  // wheel angular rates (rad/s)
  double w[4];
  for (int i=0;i<4;i++) {
    double rev = (double)de[i] / ticksPerRev;
    w[i] = (rev * twoPi) / dt;
  }

  // mecanum forward kinematics
  const double R   = CFG.R;
  const double Lsum= (CFG.Lx + CFG.Ly);

  vx = (R/4.0) * ( w[0] + w[1] + w[2] + w[3] );
  vy = (R/4.0) * (-w[0] + w[1] + w[2] - w[3] );
  wz = (R/(4.0*Lsum)) * (-w[0] + w[1] - w[2] + w[3]);

  // Save for next delta
  for (int i=0;i<4;i++) od.enc_prev[i] = enc[i];
}

// Integrate pose with simple Euler step
static void integrate_pose(Odom& od, double vx, double vy, double wz, double dt){
  od.theta += wz * dt;
  // rotate body velocities into world frame
  double c = std::cos(od.theta), s = std::sin(od.theta);
  od.x += ( c*vx - s*vy ) * dt;
  od.y += ( s*vx + c*vy ) * dt;
}

// ===============================
// Raw mode for teleop
// ===============================
static void set_stdin_raw(bool raw){
  static termios oldt{}; static bool have=false;
  if (raw){
    if (!have){ tcgetattr(STDIN_FILENO, &oldt); have=true; }
    termios t = oldt; cfmakeraw(&t); tcsetattr(STDIN_FILENO, TCSANOW, &t);
  } else if (have){
    tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
  }
}

// ===============================
// Action: move forward by distance (meters) using encoder odometry
// ===============================
static int move_forward(int fd, double meters){
  const double period = 0.02; // 50 Hz command loop
  double sent_vx = 0.0;
  double sign    = (meters>=0)? +1.0 : -1.0;
  double target  = std::fabs(meters);

  Telemetry tlm;
  Odom od{};
  double progress = 0.0;

  // Prime TLM and odometry
  std::string line;
  auto tPrev = std::chrono::steady_clock::now();

  for (;;) {
    // 1) Read one telemetry line (blocking up to ~50ms)
    if (!read_line(fd, line, 50)) continue;
    if (!parse_TLM(line, tlm)) continue;

    // 2) Compute dt since last iteration
    auto tNow = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(tNow - tPrev).count();
    if (dt <= 0) dt = period;
    tPrev = tNow;

    // 3) Either use encoder odometry (default) or ESP32-reported actuals
    double vx, vy, wz;
    if (!CFG.useActual) {
      encoders_to_body(tlm.enc, od, dt, vx, vy, wz);
    } else {
      vx = tlm.act_vx; vy = tlm.act_vy; wz = tlm.act_omega;
    }
    integrate_pose(od, vx, vy, wz, dt);

    // progress measured along initial body-forward; use |vx| integral
    progress += std::fabs(vx) * dt;

    // 4) Compute distance remaining and trapezoid velocity
    double dist_rem = std::max(0.0, target - progress);
    sent_vx = trap_next_v(std::fabs(sent_vx), CFG.vmax, CFG.amax, dist_rem, period) * sign;

    // 5) Send command (body forward)
    send_set_vxy(fd, sent_vx, 0.0, 0.0);

    // 6) Exit when complete
    if (progress >= target) break;

    // Loop pacing: sleep remainder
    usleep((int)(period * 1e6));
  }

  // Stop & settle
  for (int i=0;i<5;i++){ send_set_vxy(fd,0,0,0); usleep(20000); }
  std::cout << "Forward done. Pose x="<<od.x<<" y="<<od.y<<" th="<<od.theta<<"\n";
  return 0;
}

// ===============================
// Action: turn in place (degrees) using encoder odometry
// ===============================
static int turn_in_place(int fd, double deg){
  const double period = 0.02; // 50 Hz
  double target = std::fabs(deg) * M_PI/180.0;
  double sign   = (deg>=0)? +1.0 : -1.0;
  double sent_wz= 0.0;

  Telemetry tlm;
  Odom od{};
  double turned = 0.0;

  std::string line;
  auto tPrev = std::chrono::steady_clock::now();

  for (;;) {
    if (!read_line(fd, line, 50)) continue;
    if (!parse_TLM(line, tlm)) continue;

    auto tNow = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(tNow - tPrev).count();
    if (dt <= 0) dt = period;
    tPrev = tNow;

    double vx, vy, wz;
    if (!CFG.useActual) {
      encoders_to_body(tlm.enc, od, dt, vx, vy, wz);
    } else {
      vx = tlm.act_vx; vy = tlm.act_vy; wz = tlm.act_omega;
    }
    integrate_pose(od, vx, vy, wz, dt);

    turned = std::fabs(od.theta);
    double rem = std::max(0.0, target - turned);

    sent_wz = trap_next_v(std::fabs(sent_wz), CFG.wmax, CFG.alphamax, rem, period) * sign;
    send_set_vxy(fd, 0.0, 0.0, sent_wz);

    if (turned >= target) break;
    usleep((int)(period * 1e6));
  }

  for (int i=0;i<5;i++){ send_set_vxy(fd,0,0,0); usleep(20000); }
  std::cout << "Turn done. Pose x="<<od.x<<" y="<<od.y<<" th="<<od.theta<<" rad\n";
  return 0;
}

// ===============================
// Teleop (keyboard): W/S forward, Q/E strafe, A/D yaw, X stop, ESC quit
// ===============================
static int teleop(int fd){
  std::cout<<"Teleop: W/S=fwd/back, A/D=turn, Q/E=strafe, X=stop, ESC=quit\n";
  set_stdin_raw(true);
  double vx=0, vy=0, wz=0;
  const double step_v = 0.05;
  const double step_w = 0.10;
  while (true){
    char c=0; if (::read(STDIN_FILENO, &c, 1)!=1) continue;
    if (c==27) break; // ESC
    if (c=='x' || c=='X'){ vx=vy=wz=0; }
    if (c=='w' || c=='W'){ vx += step_v; }
    if (c=='s' || c=='S'){ vx -= step_v; }
    if (c=='q' || c=='Q'){ vy += step_v; }
    if (c=='e' || c=='E'){ vy -= step_v; }
    if (c=='a' || c=='A'){ wz += step_w; }
    if (c=='d' || c=='D'){ wz -= step_w; }
    auto clamp=[&](double v,double lo,double hi){ return std::max(lo,std::min(hi,v)); };
    vx = clamp(vx,-CFG.vmax,CFG.vmax);
    vy = clamp(vy,-CFG.vmax,CFG.vmax);
    wz = clamp(wz,-CFG.wmax,CFG.wmax);
    send_set_vxy(fd, vx, vy, wz);
  }
  set_stdin_raw(false);
  for (int i=0;i<5;i++){ send_set_vxy(fd,0,0,0); usleep(20000); }
  return 0;
}

// ===============================
// CLI & main
// ===============================
static void usage(const char* prog){
  std::cout <<
  "Usage: " << prog << " [--port /dev/serial0] [--baud 1000000]\n"
  "       [--forward M] [--turn DEG] [--teleop]\n"
  "       [--vmax 0.35] [--amax 0.6] [--wmax 1.5] [--alphamax 2.5]\n"
  "       [--ticks 600] [--r 0.065] [--lx 0.14] [--ly 0.14]\n"
  "       [--use-actual]\n";
}

int main(int argc, char** argv){
  double forward_m = NAN;
  double turn_deg   = NAN;
  bool doTeleop=false;

  // Parse CLI
  for (int i=1;i<argc;i++){
    std::string a = argv[i];
    auto need = [&](int i){ return i+1<argc; };
    if (a=="--port" && need(i)) CFG.port=argv[++i];
    else if (a=="--baud" && need(i)) CFG.baud=std::atoi(argv[++i]);
    else if (a=="--forward" && need(i)) forward_m = std::atof(argv[++i]);
    else if (a=="--turn" && need(i))    turn_deg  = std::atof(argv[++i]);
    else if (a=="--vmax" && need(i))    CFG.vmax = std::atof(argv[++i]);
    else if (a=="--amax" && need(i))    CFG.amax = std::atof(argv[++i]);
    else if (a=="--wmax" && need(i))    CFG.wmax = std::atof(argv[++i]);
    else if (a=="--alphamax" && need(i)) CFG.alphamax = std::atof(argv[++i]);
    else if (a=="--ticks" && need(i))   CFG.ticksPerRev = std::atoi(argv[++i]);
    else if (a=="--r" && need(i))       CFG.R = std::atof(argv[++i]);
    else if (a=="--lx" && need(i))      CFG.Lx = std::atof(argv[++i]);
    else if (a=="--ly" && need(i))      CFG.Ly = std::atof(argv[++i]);
    else if (a=="--use-actual")         CFG.useActual = true;
    else if (a=="--teleop")             doTeleop=true;
    else { usage(argv[0]); return 1; }
  }

  int fd = open_uart(CFG.port, CFG.baud);
  if (fd<0){ std::cerr<<"Failed to open "<<CFG.port<<"\n"; return 1; }

  // Non-fatal handshake: ESP32 prints "READY" once at boot.
  // We just try to read a few lines to sync; not required.
  std::string line;
  for (int i=0;i<50;i++){ if (read_line(fd,line,50)) { /* sync */ } }

  int rc=0;
  if (!std::isnan(forward_m)) rc = move_forward(fd, forward_m);
  if (!std::isnan(turn_deg))  rc = turn_in_place(fd, turn_deg);
  if (doTeleop) rc = teleop(fd);

  // Ensure stop on exit
  for (int i=0;i<3;i++){ send_set_vxy(fd,0,0,0); usleep(20000); }
  return rc;
}
