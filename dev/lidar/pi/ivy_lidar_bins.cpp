// Ivy: RPLIDAR C1 scan -> 36 local polar-distance bins.
// Uses the Slamtec SDK; the ESP does pole/base rotation later.
// Protocol: IVY,<sequence>,<lidar_id>,<bin0_mm>,...,<bin35_mm>\n
#include <array>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include "sl_lidar.h"
#include "sl_lidar_driver.h"

using namespace sl;

namespace {
constexpr int kBinCount = 36;
constexpr float kBinWidthDegrees = 10.0f;
constexpr int kNoMeasurement = -1;
constexpr int kMinDistanceMm = 50;
constexpr int kMaxDistanceMm = 12000;
constexpr int kMinQuality = 1;
volatile std::sig_atomic_t g_stop = 0;

struct Options {
    std::string lidar_port;
    unsigned int baud = 460800;
    int lidar_id = 0;
    std::string output_port = "-";
    unsigned int output_baud = 460800;
};

void onSignal(int) { g_stop = 1; }

void usage(const char* program) {
    std::cerr << "Usage: " << program
              << " --lidar /dev/ttyUSB0 [--baud 460800] [--id 0]"
              << " [--out -|/dev/ttyACM0] [--out-baud 460800]\n";
}

bool parseUnsigned(const char* text, unsigned int& value) {
    char* end = nullptr;
    errno = 0;
    const unsigned long parsed = std::strtoul(text, &end, 10);
    if (errno != 0 || end == text || *end != '\0' || parsed > UINT32_MAX) return false;
    value = static_cast<unsigned int>(parsed);
    return true;
}

bool parseInt(const char* text, int& value) {
    char* end = nullptr;
    errno = 0;
    const long parsed = std::strtol(text, &end, 10);
    if (errno != 0 || end == text || *end != '\0' ||
        parsed < INT32_MIN || parsed > INT32_MAX) return false;
    value = static_cast<int>(parsed);
    return true;
}

bool parseOptions(int argc, char** argv, Options& options) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg(argv[i]);
        if (arg == "--lidar" && i + 1 < argc) options.lidar_port = argv[++i];
        else if (arg == "--baud" && i + 1 < argc && parseUnsigned(argv[++i], options.baud)) {}
        else if (arg == "--id" && i + 1 < argc && parseInt(argv[++i], options.lidar_id)) {}
        else if (arg == "--out" && i + 1 < argc) options.output_port = argv[++i];
        else if (arg == "--out-baud" && i + 1 < argc && parseUnsigned(argv[++i], options.output_baud)) {}
        else return false;
    }
    return !options.lidar_port.empty();
}

speed_t baudConstant(unsigned int baud) {
    switch (baud) {
        case 9600: return B9600;
        case 19200: return B19200;
        case 38400: return B38400;
        case 57600: return B57600;
        case 115200: return B115200;
        case 230400: return B230400;
        case 460800: return B460800;
        default: return 0;
    }
}

int openOutput(const Options& options) {
    if (options.output_port == "-") return STDOUT_FILENO;
    const speed_t speed = baudConstant(options.output_baud);
    if (speed == 0) {
        std::cerr << "Unsupported --out-baud value\n";
        return -1;
    }
    const int fd = open(options.output_port.c_str(), O_WRONLY | O_NOCTTY | O_SYNC);
    if (fd < 0) {
        std::perror(("Cannot open output " + options.output_port).c_str());
        return -1;
    }
    termios tty{};
    if (tcgetattr(fd, &tty) != 0) {
        std::perror("tcgetattr");
        close(fd);
        return -1;
    }
    cfsetispeed(&tty, speed);
    cfsetospeed(&tty, speed);
    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
    tty.c_cflag |= CLOCAL | CREAD;
    tty.c_cflag &= ~(PARENB | PARODD | CSTOPB | CRTSCTS);
    tty.c_iflag &= ~(IXON | IXOFF | IXANY | IGNBRK | ICRNL | INLCR);
    tty.c_lflag = 0;
    tty.c_oflag = 0;
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 5;
    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        std::perror("tcsetattr");
        close(fd);
        return -1;
    }
    return fd;
}

bool writeAll(int fd, const std::string& line) {
    size_t sent = 0;
    while (sent < line.size()) {
        const ssize_t count = write(fd, line.data() + sent, line.size() - sent);
        if (count > 0) sent += static_cast<size_t>(count);
        else if (count < 0 && errno == EINTR) continue;
        else {
            std::perror("write");
            return false;
        }
    }
    return true;
}

int qualityOf(const sl_lidar_response_measurement_node_hq_t& node) {
    return node.quality >> SL_LIDAR_RESP_MEASUREMENT_QUALITY_SHIFT;
}

std::array<int, kBinCount> makeBins(
    const sl_lidar_response_measurement_node_hq_t* nodes, size_t count) {
    std::array<int, kBinCount> bins{};
    bins.fill(kNoMeasurement);
    for (size_t i = 0; i < count; ++i) {
        const auto& node = nodes[i];
        if (qualityOf(node) < kMinQuality) continue;
        const int distance_mm = static_cast<int>(std::lround(node.dist_mm_q2 / 4.0));
        if (distance_mm < kMinDistanceMm || distance_mm > kMaxDistanceMm) continue;
        float angle = node.angle_z_q14 * 90.0f / 16384.0f;
        while (angle < 0.0f) angle += 360.0f;
        while (angle >= 360.0f) angle -= 360.0f;
        const int bin = static_cast<int>(angle / kBinWidthDegrees);
        if (bins[bin] == kNoMeasurement || distance_mm < bins[bin]) bins[bin] = distance_mm;
    }
    return bins;
}

std::string encodeFrame(uint32_t sequence, int lidar_id,
                        const std::array<int, kBinCount>& bins) {
    std::string line = "IVY," + std::to_string(sequence) + "," + std::to_string(lidar_id);
    for (const int distance : bins) line += "," + std::to_string(distance);
    return line + "\n";
}

bool lidarHealthy(ILidarDriver* driver) {
    sl_lidar_response_device_health_t health{};
    const sl_result result = driver->getHealth(health);
    if (SL_IS_FAIL(result)) {
        std::cerr << "Cannot read LiDAR health: 0x" << std::hex << result << std::dec << '\n';
        return false;
    }
    if (health.status == SL_LIDAR_STATUS_ERROR) {
        std::cerr << "LiDAR reports an internal error. Power-cycle it and retry.\n";
        return false;
    }
    return true;
}
}  // namespace

int main(int argc, char** argv) {
    Options options;
    if (!parseOptions(argc, argv, options)) {
        usage(argv[0]);
        return 2;
    }
    // Do not open a USB-connected ESP before the C1 has produced its first
    // scan. Opening an ESP serial port can reset the ESP, and its brief boot
    // current spike used to overlap the LiDAR motor/scan startup.
    int output_fd = -1;
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    ILidarDriver* driver = *createLidarDriver();
    IChannel* channel = nullptr;
    if (!driver) {
        std::cerr << "Could not allocate Slamtec driver.\n";
        return 1;
    }
    channel = *createSerialPortChannel(options.lidar_port.c_str(), options.baud);
    if (!channel || SL_IS_FAIL(driver->connect(channel))) {
        std::cerr << "Could not connect to " << options.lidar_port << " at "
                  << options.baud << " baud.\n";
        delete driver;
        if (channel) delete channel;
        return 1;
    }
    if (!lidarHealthy(driver)) {
        driver->disconnect();
        delete driver;
        delete channel;
        return 1;
    }

    // This matches ultra_simple's SDK flow.
    driver->setMotorSpeed();
    const sl_result start_result = driver->startScan(0, 1);
    if (SL_IS_FAIL(start_result)) {
        std::cerr << "Could not start scan: 0x" << std::hex << start_result << std::dec << '\n';
        driver->disconnect();
        delete driver;
        delete channel;
        return 1;
    }

    std::cerr << "Scanning. Ctrl+C stops the LiDAR safely.\n";
    uint32_t sequence = 0;
    while (!g_stop) {
        sl_lidar_response_measurement_node_hq_t nodes[8192];
        size_t count = sizeof(nodes) / sizeof(nodes[0]);
        const sl_result result = driver->grabScanDataHq(nodes, count);
        if (SL_IS_FAIL(result)) {
            std::cerr << "grabScanDataHq failed: 0x" << std::hex << result << std::dec << '\n';
            continue;
        }
        driver->ascendScanData(nodes, count);

        if (output_fd < 0) {
            std::cerr << "First LiDAR scan received; opening output port.\n";
            output_fd = openOutput(options);
            if (output_fd < 0) break;

            // A USB serial open may reset an ESP development board. The C1 is
            // already scanning now, so waiting briefly cannot affect startup.
            if (options.output_port != "-") usleep(500000);
            std::cerr << "Sending 36-bin frames. Ctrl+C stops safely.\n";
        }
        if (!writeAll(output_fd, encodeFrame(sequence++, options.lidar_id, makeBins(nodes, count)))) break;
    }

    driver->stop();
    driver->setMotorSpeed(0);
    driver->disconnect();
    delete driver;
    delete channel;
    if (output_fd >= 0 && output_fd != STDOUT_FILENO) close(output_fd);
    return 0;
}
