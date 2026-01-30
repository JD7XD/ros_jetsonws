#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
 
#include <atomic>
#include <chrono>
#include <cstring>
#include <functional>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>
#include <vector>
 
using namespace std::chrono_literals;
 
// --- Protocol Constants ---
static const int SWITCH_CMD_LEN = 27;
static const size_t RETURN_HEADER_LEN = 32; 
static const size_t RETURN_ECHO_LEN = 1000;
static const size_t RETURN_TOTAL = RETURN_HEADER_LEN + RETURN_ECHO_LEN + 1;
 
// --- Helper: Current Time String ---
static std::string now_str() {
    using namespace std::chrono;
    auto t = system_clock::now();
    std::time_t tt = system_clock::to_time_t(t);
    auto ms = duration_cast<milliseconds>(t.time_since_epoch()) % 1000;
    char buf[64];
    std::tm tm{};
    localtime_r(&tt, &tm);
    std::strftime(buf, sizeof(buf), "%F %T", &tm);
    char out[80];
    std::snprintf(out, sizeof(out), "%s.%03lld", buf, (long long)ms.count());
    return std::string(out);
}
 
// --- Helper: Receive exact N bytes ---
ssize_t recv_all(int fd, void* buf, size_t n) {
    uint8_t* p = static_cast<uint8_t*>(buf);
    size_t got = 0;
    while (got < n) {
        ssize_t r = recv(fd, p + got, n - got, 0);
        if (r <= 0) return r; 
        got += static_cast<size_t>(r);
    }
    return static_cast<ssize_t>(got);
}
 
// --- Client Handler (The Core Logic) ---
void handle_client(int client_fd, const std::string& peer_ip) {
    std::cout << "[" << now_str() << "] Connection from " << peer_ip << "\n";
 
    while (true) {
        uint8_t cmd[SWITCH_CMD_LEN];
        ssize_t r = recv_all(client_fd, cmd, SWITCH_CMD_LEN);
        // Handle Disconnection
        if (r == 0) {
            std::cout << "[" << now_str() << "] Peer " << peer_ip << " closed connection\n";
            break;
        } else if (r < 0) {
            perror("recv");
            break;
        }
 
        // =========================================================================
        // =======================  FULL DATA PARSING LOGIC  =======================
        // =========================================================================
        std::cout << "\n[" << now_str() << "] >>> INCOMING SWITCH COMMAND PARSED DATA <<<\n";
        // --- Header ---
        std::cout << "  [Header]     Signature:     " << std::hex << std::uppercase 
<< (int)cmd[0] << " " << (int)cmd[1] << std::dec << " (Expect FE 44)\n";
        // --- Sonar Configuration ---
        std::cout << "  [Byte 02]    Head ID:       " << (int)cmd[2] << "\n";
        std::cout << "  [Byte 03]    Range:         " << (int)cmd[3] << " meters\n";
        std::cout << "  [Byte 04]    Reverse/Res:   " << (int)cmd[4] << "\n";
        // --- Calculate 16-bit Angle (Little Endian: Byte 5 is LSB, Byte 6 is MSB) ---
        uint16_t train_angle = (uint16_t)cmd[5] | ((uint16_t)cmd[6] << 8);
        double angle_degrees = train_angle * 0.1; // Usually 0.1 degree steps (approx)
        std::cout << "  [Byte 05-06] Train Angle:   " << train_angle << " raw (" 
<< std::fixed << std::setprecision(1) << angle_degrees << " deg)\n";
        std::cout << "  [Byte 07]    Sector Width:  " << (int)cmd[7] << " deg\n";
        std::cout << "  [Byte 08]    Start Gain:    " << (int)cmd[8] << " %\n";
        std::cout << "  [Byte 09]    Log/Slope:     " << (int)cmd[9] << " dB\n";
        std::cout << "  [Byte 10]    Min Range/Abs: " << (int)cmd[10] << "\n";
        std::cout << "  [Byte 11]    Absorption:    " << (int)cmd[11] << " dB/km\n";
        std::cout << "  [Byte 12]    (Reserved):    " << (int)cmd[12] << "\n";
        // --- Packet Control ---
        std::cout << "  [Byte 13]    Packet Req ID: " << (int)cmd[13] << "\n";
        std::cout << "  [Byte 14]    Pulse Length:  " << (int)cmd[14] << " uS\n";
        std::cout << "  [Byte 15]    Video Scale:   " << (int)cmd[15] << "\n";
        // --- Reserved / Advanced ---
        std::cout << "  [Byte 16-18] (Reserved):    " << (int)cmd[16] << " " << (int)cmd[17] << " " << (int)cmd[18] << "\n";
        // --- Mode Settings ---
        std::string mode_name = (cmd[19] == 8) ? "8-bit (IUX)" : ((cmd[19] == 16) ? "16-bit (IVX)" : "Unknown");
        std::cout << "  [Byte 19]    Data Bits:     " << (int)cmd[19] << " -> " << mode_name << "\n";
        std::cout << "  [Byte 20-21] (Reserved):    " << (int)cmd[20] << " " << (int)cmd[21] << "\n";
        std::cout << "  [Byte 22]    Run Mode:      " << (int)cmd[22] << "\n";
        std::cout << "  [Byte 23-24] (Reserved):    " << (int)cmd[23] << " " << (int)cmd[24] << "\n";
        std::cout << "  [Byte 25]    Frequency:     " << (int)cmd[25] << " kHz\n";
        // --- Footer ---
        std::cout << "  [Byte 26]    Terminator:    " << std::hex << (int)cmd[26] << std::dec << " (Expect FD)\n";
        std::cout << "------------------------------------------------------------\n";
        // =========================================================================
 
        // Validate header and terminator
        if (cmd[0] != 0xFE || cmd[1] != 0x44 || cmd[26] != 0xFD) {
            std::cerr << "ERROR: Invalid Protocol Header/Footer\n";
            continue;
        }
 
        // Logic variables for response building
        uint8_t range_val = cmd[3];         
        uint8_t start_gain = cmd[8];        
        uint8_t packet_req = cmd[13];        
        uint8_t data_points_b = cmd[19];    
        uint8_t run_mode = cmd[22];          
        uint8_t frequency = cmd[25];        
 
        bool isIUX = (data_points_b == 8);
        bool isIVX = (data_points_b == 16);
        unsigned max_pkts = isIUX ? 8u : (isIVX ? 16u : 8u);
 
        // Build Response Buffer
        std::vector<uint8_t> resp(RETURN_TOTAL, 0);
        // Header
        resp[0] = 'I';
        resp[1] = (isIUX ? 'U' : (isIVX ? 'V' : 'U')); 
        resp[2] = 'X';
        resp[3] = 0x10;   
        resp[4] = 0x40;   
        resp[5] = packet_req & 0xFF;
        resp[6] = 1; 
        resp[7] = range_val;
        // Data Length (1000 bytes)
        uint16_t dataBytes = static_cast<uint16_t>(RETURN_ECHO_LEN);
        resp[10] = static_cast<uint8_t>((dataBytes >> 8) & 0xFF);
        resp[11] = static_cast<uint8_t>(dataBytes & 0xFF);
        // Echo Parameters
        resp[22] = run_mode;
        resp[24] = 0;              
        resp[25] = frequency;      
 
        // Fill Dummy Echo Data (Pattern generation)
        for (size_t i = 0; i < RETURN_ECHO_LEN; ++i) {
            // Create a moving pattern based on Packet ID so it looks "live"
            uint8_t v = static_cast<uint8_t>((packet_req & 0xFF) ^ (i & 0xFF) ^ (range_val & 0xFF));
            v = static_cast<uint8_t>((v + (i >> 2)) & 0xFF);
            resp[RETURN_HEADER_LEN + i] = v;
        }
        // Footer
        resp[RETURN_HEADER_LEN + RETURN_ECHO_LEN] = 0xFC;
 
        // Send Response
        ssize_t sent = send(client_fd, resp.data(), resp.size(), 0);
        if (sent < 0) {
            perror("send");
            break;
        }
        // Throttle to prevent CPU hogging
        std::this_thread::sleep_for(5ms);
    }
    close(client_fd);
}
 
// --- Main Entry Point ---
int main(int argc, char* argv[]) {
    std::string bind_ip = "192.168.81.69";
    uint16_t bind_port = 4040;
    // Command line arguments override
    if (argc >= 2) bind_ip = argv[1];
    if (argc >= 3) bind_port = static_cast<uint16_t>(std::stoi(argv[2]));
 
    std::cout << "==========================================\n";
    std::cout << "   DeltaT Sonar Simulator (Full Parse)    \n";
    std::cout << "==========================================\n";
    std::cout << "Binding to " << bind_ip << ":" << bind_port << "\n";
 
    // Create Socket
    int srv = socket(AF_INET, SOCK_STREAM, 0);
    if (srv < 0) { perror("socket"); return 1; }
 
    // Allow Address Reuse
    int opt = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
 
    // Bind
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(bind_port);
    if (inet_pton(AF_INET, bind_ip.c_str(), &addr.sin_addr) != 1) {
        std::cerr << "Invalid bind IP: " << bind_ip << "\n";
        close(srv);
        return 1;
    }
 
    if (bind(srv, (sockaddr*)&addr, sizeof(addr)) < 0) {
        perror("bind");
        close(srv);
        return 1;
    }
 
    // Listen
    if (listen(srv, 4) < 0) {
        perror("listen");
        close(srv);
        return 1;
    }
 
    std::cout << "[" << now_str() << "] Waiting for client connection...\n";
 
    // Accept Loop
    std::atomic<bool> running(true);
    while (running) {
        sockaddr_in peer{};
        socklen_t plen = sizeof(peer);
        int c = accept(srv, (sockaddr*)&peer, &plen);
        if (c < 0) {
            perror("accept");
            break;
        }
        char peerbuf[INET_ADDRSTRLEN];
        inet_ntop(AF_INET, &peer.sin_addr, peerbuf, sizeof(peerbuf));
        std::string peer_ip(peerbuf);
        // Handle client in a separate thread
        std::thread t(handle_client, c, peer_ip);
        t.detach();
    }
 
    close(srv);
    return 0;
}