// pi_mecanum_client.cpp
// Raspberry Pi host program for ESP32-S3 mecanum rover
// - Sends SET_VXYW,vx,vy,wz\n at 50–100 Hz
// - Provides "move forward by distance" and "turn in place by angle" with trapezoidal profiles
// - Consumes TLM2 telemetry: TLM2,ts,x,y,theta,vx,vy,wz,w1..w4,I1..I4,faults
//
// Build: g++ -std=c++17 -O2 pi_mecanum_client.cpp -o pi_mecanum_client
//
// Usage examples:
//   ./pi_mecanum_client --forward 2.0
//   ./pi_mecanum_client --turn 90
//   ./pi_mecanum_client --teleop
//
// Notes:
// - Assumes ESP32 firmware from our last step (with TLM2 and SET_VXYW).
// - Uses /dev/serial0 @ 1,000,000 baud by default; override with --port/--baud.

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

struct Telemetry {
  uint32_t ts_ms=0;
  double x=0, y=0, theta=0;
  double vx=0, vy=0, wz=0;
  uint32_t faults=0;
  bool valid=false;
};

static int open_uart(const char* dev, int baud) {
  int fd = ::open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) return -1;

  termios tio{};
  if (tcgetattr(fd, &tio) != 0) { ::close(fd); return -1; }
  cfmakeraw(&tio);

  // Try common speeds; fall back to 115200 if unsupported
  speed_t spd = B115200;
  switch (baud) {
    case 115200: spd = B115200; break;
#ifdef B1000000
    case 1000000: spd = B1000000; break;
#endif
    case 921600:
#ifdef B921600
      spd = B921600;
#else
      spd = B115200;
#endif
      break;
    default:
      // unsupported exact baud -> choose nearest common
      spd = (baud >= 921600) ? B921600 : B115200;
      break;
  }

  cfsetispeed(&tio, spd);
  cfsetospeed(&tio, spd);
  tio.c_cflag |= (CLOCAL | CREAD);
  tio.c_cc[VMIN]  = 0;
  tio.c_cc[VTIME] = 0;

  if (tcsetattr(fd, TCSANOW, &tio) != 0) { ::close(fd); return -1; }
  int flags = fcntl(fd, F_GETFL);
  fcntl(fd, F_SETFL, flags & ~O_NONBLOCK); // blocking reads in our helpers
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

static std::vector<std::string> splitCSV(const std::string& s){
  std::vector<std::string> v; v.reserve(24);
  std::stringstream ss(s); std::string t;
  while (std::getline(ss, t, ',')) v.push_back(t);
  return v;
}

static bool parse_TLM2(const std::string& line, Telemetry& t){
  if (line.rfind("TLM2,",0)!=0) return false;
  auto tok = splitCSV(line);
  // Expect: TLM2, ts, x, y, theta, vx, vy, wz, w1, w2, w3, w4, I1, I2, I3, I4, faults
  if (tok.size() < 17) return false;
  try {
    t.ts_ms = std::stoul(tok[1]);
    t.x     = std::stod(tok[2]);
    t.y     = std::stod(tok[3]);
    t.theta = std::stod(tok[4]);
    t.vx    = std::stod(tok[5]);
    t.vy    = std::stod(tok[6]);
    t.wz    = std::stod(tok[7]);
    t.faults= std::stoul(tok[16]);
    t.valid = true;
    return true;
  } catch (...) { return false; }
}

static void send_set_vxyw(int fd, double vx, double vy, double wz){
  char buf[128];
  int n = std::snprintf(buf, sizeof(buf), "SET_VXYW,%.6f,%.6f,%.6f\n", vx, vy, wz);
  ::write(fd, buf, n);
}

// Trapezoid step: returns next velocity given remaining distance
static double trap_next_v(double v, double vmax, double a, double dist_rem, double dt){
  // distance needed to stop from current v
  double d_stop = (v*v) / (2.0*a);
  if (dist_rem <= d_stop) {
    // decel
    v -= a*dt;
  } else if (v < vmax) {
    // accel
    v += a*dt;
  }
  // clamp
  if (v >  vmax) v = vmax;
  if (v < -vmax) v = -vmax;
  // don't reverse sign due to numeric
  if (dist_rem <= 0 && v > 0) v = 0;
  return v;
}

static double wrapPI(double a){
  while (a >  M_PI) a -= 2*M_PI;
  while (a < -M_PI) a += 2*M_PI;
  return a;
}

// ACTIONS
static int move_forward(int fd, double meters, double vmax, double a){
  // Positive meters => +vx; negative => -vx
  const double period = 0.02; // 50 Hz host command stream
  double sent_vx = 0.0;
  double sign    = (meters>=0)? +1.0 : -1.0;
  double target  = std::fabs(meters);
  double progress= 0.0;

  // zero heading command
  send_set_vxyw(fd, 0,0,0);

  auto t0 = std::chrono::steady_clock::now();
  Telemetry tlm;

  while (progress < target) {
    // compute remaining distance along the commanded direction.
    // we mostly trust trapezoid; optionally integrate tlm.vx
    double dist_rem = (target - progress);

    // update velocity via trapezoid
    sent_vx = trap_next_v(std::fabs(sent_vx), vmax, a, dist_rem, period) * sign;

    // send command
    send_set_vxyw(fd, sent_vx, 0.0, 0.0);

    // read any telemetry for ~period
    auto t_end = std::chrono::steady_clock::now() + std::chrono::milliseconds(int(period*1000));
    while (std::chrono::steady_clock::now() < t_end) {
      std::string line;
      if (!read_line(fd, line, 10)) continue;
      if (parse_TLM2(line, tlm)) {
        // advance progress by body vx * dt (approx)
        progress += std::fabs(tlm.vx) * 0.010; // 10ms chunk per loop iteration
      }
    }

    // safety: break if taking too long
    auto elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    if (elapsed > 30.0) { std::cerr<<"timeout\n"; break; }
  }

  // stop
  for (int i=0;i<5;i++){ send_set_vxyw(fd, 0,0,0); usleep(20000); }
  return 0;
}

static int turn_in_place(int fd, double deg, double wmax, double alphamax){
  // positive deg => CCW
  const double period = 0.02; // 50 Hz
  double sent_wz = 0.0;
  double target  = std::fabs(deg) * M_PI/180.0;
  double progress= 0.0;
  double sign    = (deg>=0)? +1.0 : -1.0;

  send_set_vxyw(fd, 0,0,0);
  auto t0 = std::chrono::steady_clock::now();
  Telemetry tlm;

  while (progress < target) {
    double rem = (target - progress);
    sent_wz = trap_next_v(std::fabs(sent_wz), wmax, alphamax, rem, period) * sign;
    send_set_vxyw(fd, 0.0, 0.0, sent_wz);

    auto t_end = std::chrono::steady_clock::now() + std::chrono::milliseconds(int(period*1000));
    while (std::chrono::steady_clock::now() < t_end) {
      std::string line;
      if (!read_line(fd, line, 10)) continue;
      if (parse_TLM2(line, tlm)) {
        progress += std::fabs(tlm.wz) * 0.010; // integrate 10ms chunks
      }
    }

    auto elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    if (elapsed > 20.0) { std::cerr<<"timeout\n"; break; }
  }

  for (int i=0;i<5;i++){ send_set_vxyw(fd, 0,0,0); usleep(20000); }
  return 0;
}

// quick teleop (W/S forward, A/D turn, Q/E strafe, X stop, ESC quit)
static void set_stdin_raw(bool raw){
  static termios oldt{};
  static bool have=false;
  if (raw){
    if (!have){ tcgetattr(STDIN_FILENO, &oldt); have=true; }
    termios t = oldt; cfmakeraw(&t); tcsetattr(STDIN_FILENO, TCSANOW, &t);
  } else if (have){
    tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
  }
}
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
    // clamp to sane limits
    auto clamp=[&](double v,double lo,double hi){ return std::max(lo,std::min(hi,v)); };
    vx = clamp(vx,-0.6,0.6); vy = clamp(vy,-0.6,0.6); wz = clamp(wz,-2.0,2.0);
    send_set_vxyw(fd, vx, vy, wz);
  }
  set_stdin_raw(false);
  // stop
  for (int i=0;i<5;i++){ send_set_vxyw(fd,0,0,0); usleep(20000); }
  return 0;
}

static void usage(const char* prog){
  std::cout <<
  "Usage: " << prog << " [--port /dev/serial0] [--baud 1000000]\n"
  "       [--forward M] [--turn DEG]\n"
  "       [--vmax 0.4] [--amax 0.6] [--wmax 1.5] [--alphamax 2.5]\n"
  "       [--teleop]\n";
}

int main(int argc, char** argv){
  const char* port="/dev/serial0";
  int baud=1000000;
  double forward_m = NAN;
  double turn_deg   = NAN;
  double vmax=0.35, amax=0.6;         // linear limits (m/s, m/s^2)
  double wmax=1.5, alphamax=2.5;      // angular limits (rad/s, rad/s^2)
  bool doTeleop=false;

  for (int i=1;i<argc;i++){
    std::string a = argv[i];
    auto need = [&](int i){ return i+1<argc; };
    if (a=="--port" && need(i)) port=argv[++i];
    else if (a=="--baud" && need(i)) baud=std::atoi(argv[++i]);
    else if (a=="--forward" && need(i)) forward_m = std::atof(argv[++i]);
    else if (a=="--turn" && need(i))    turn_deg  = std::atof(argv[++i]);
    else if (a=="--vmax" && need(i))    vmax = std::atof(argv[++i]);
    else if (a=="--amax" && need(i))    amax = std::atof(argv[++i]);
    else if (a=="--wmax" && need(i))    wmax = std::atof(argv[++i]);
    else if (a=="--alphamax" && need(i)) alphamax = std::atof(argv[++i]);
    else if (a=="--teleop") doTeleop=true;
    else { usage(argv[0]); return 1; }
  }

  int fd = open_uart(port, baud);
  if (fd<0){ std::cerr<<"Failed to open "<<port<<"\n"; return 1; }

  // optional handshake
  write_line(fd, "PING");
  std::string line;
  for (int i=0;i<50;i++){ if (read_line(fd,line,50) && line=="PONG") break; }

  int rc=0;
  if (!std::isnan(forward_m)) rc = move_forward(fd, forward_m, vmax, amax);
  if (!std::isnan(turn_deg))  rc = turn_in_place(fd, turn_deg, wmax, alphamax);
  if (doTeleop) rc = teleop(fd);

  // stop on exit
  for (int i=0;i<3;i++){ send_set_vxyw(fd,0,0,0); usleep(20000); }
  return rc;
}
