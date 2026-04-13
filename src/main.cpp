#include <cmath>
#include <parser/ArgumentParser.hpp>
#include <client/udp.hpp>

#include <iostream>
#include <sstream>

struct vec3D {
    double x;
    double y;
    double z;
};

vec3D position;
double speed;
vec3D acceleration;
vec3D direction;

std::string callback(const std::string& message) {
    if (message == "MSG_START")
        return "";

    std::cout << "message : " << message << std::endl;

    if (size_t pos = message.find("TRUE POSITION"); pos != std::string::npos) {
        std::stringstream ss(message.substr(pos + 13));
        ss >> position.x >> position.y >> position.z;
    } else if (pos = message.find("SPEED"); pos != std::string::npos) {
        std::stringstream ss(message.substr(pos + 5));
        ss >> speed;
    } else if (pos = message.find("ACCELERATION"); pos != std::string::npos) {
        std::stringstream ss(message.substr(pos + 12));
        ss >> acceleration.x >> acceleration.y >> acceleration.z;
    } else if (pos = message.find("DIRECTION"); pos != std::string::npos) {
        std::stringstream ss(message.substr(pos + 9));
        ss >> direction.x >> direction.y >> direction.z;
    } else {
        // std::cout << "Unknown message : " << message << std::endl;
    }

    return "";
}

std::string compute(const std::string& message) {
    static int step = 0;
    constexpr double dt = 0.01;

    std::cout << "Computing step " << step++ << std::endl;

    const double accelMagnitude = std::sqrt(acceleration.x * acceleration.x + acceleration.y * acceleration.y + acceleration.z * acceleration.z);
    speed += accelMagnitude * dt;

    position.x += direction.x * speed;
    position.y += direction.y * speed;
    position.z += direction.z * speed;

    std::string result = std::to_string(position.x) + " " + std::to_string(position.y) + " " + std::to_string(position.z);

    return result;
}

int main(const int argc, const char ** argv) {
    std::string ip = "127.0.0.1";
    int port = 5000;

    cookie::ArgumentParser parser;
    parser.add_optional_string("--ip", ip);
    parser.add_optional_int("--port", port);

    parser.parse(argc, argv);

    std::cout << "starting listening on ip : " << ip << " and port : " << port << std::endl;
    cookie::client::udp client(ip.c_str(), port);

    client.map_default(callback);
    client.map_response("MSG_END", compute);

    client.start();

    client.send("READY");

    while (true) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    return 0;
}
