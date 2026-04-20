#include <parser/ArgumentParser.hpp>
#include <client/udp.hpp>

#include <iostream>
#include <sstream>

#include "KalmanFilter3D.hpp"

Eigen::Vector3d position;
Eigen::Vector3d gps_position;
bool has_gps = false;
double speed;
Eigen::Vector3d acceleration;
Eigen::Vector3d direction;
bool fast = false;

std::string callback(const std::string& message) {
    if (message == "MSG_START")
        return "";

    if (size_t pos = message.find("TRUE POSITION"); pos != std::string::npos) {
        std::stringstream ss(message.substr(pos + 13));
        ss >> position.x() >> position.y() >> position.z();
    } else if (pos = message.find("SPEED"); pos != std::string::npos) {
        std::stringstream ss(message.substr(pos + 5));
        ss >> speed;
        speed = speed / 3.6;
    } else if (pos = message.find("ACCELERATION"); pos != std::string::npos) {
        std::stringstream ss(message.substr(pos + 12));
        ss >> acceleration.x() >> acceleration.y() >> acceleration.z();
    } else if (pos = message.find("DIRECTION"); pos != std::string::npos) {
        std::stringstream ss(message.substr(pos + 9));
        ss >> direction.x() >> direction.y() >> direction.z();
    } else if (pos = message.find("POSITION"); pos != std::string::npos) {
        if (fast == false)
            std::cout << "GPS : " << message;
        std::stringstream ss(message.substr(pos + 8));
        ss >> gps_position.x() >> gps_position.y() >> gps_position.z();
        has_gps = true;
    } else {
        std::cout << "Unknown message : " << message << std::endl;
    }

    return "";
}

std::string compute(const std::string& message) {
    static int step = 0;
    static KalmanFilter3D kf;

    if (step == 540000)
        std::cout << "90 minute mandatory part done" << std::endl;

    if (step == 0) {
        Eigen::Vector3d vel = eulerToForwardVector(direction) * speed;

        // X axis
        kf.x(0) = position.x();
        kf.x(1) = vel.x();
        kf.x(2) = acceleration.x();

        // Y axis
        kf.x(3) = position.y();
        kf.x(4) = vel.y();
        kf.x(5) = acceleration.y();

        // Z axis
        kf.x(6) = position.z();
        kf.x(7) = vel.z();
        kf.x(8) = acceleration.z();
    }

    kf.predict(0.01);

    kf.update(kf.H_acceleration, kf.R_acceleration, acceleration);

    if (has_gps) {
        kf.update(kf.H_position, kf.R_position, gps_position);
        has_gps = false;
    }

    step++;

    const double filteredX = kf.x(0);
    const double filteredY = kf.x(3);
    const double filteredZ = kf.x(6);

    std::string result = std::to_string(filteredX) + " " + std::to_string(filteredY) + " " + std::to_string(filteredZ);

    return result;
}

bool run = true;

std::string stop(const std::string& message) {
    run = false;
    return "";
}

int main(const int argc, const char ** argv) {
    std::string ip = "127.0.0.1";
    int port = 5000;

    cookie::ArgumentParser parser;
    parser.add_optional_string("--ip", ip);
    parser.add_optional_int("--port", port);
    parser.add_optional_bool("--fast", fast);

    parser.parse(argc, argv);

    std::cout << "starting listening on ip : " << ip << " and port : " << port << std::endl;
    cookie::client::udp client(ip.c_str(), port);

    client.map_default(callback);
    client.map_response("MSG_END", compute);
    client.map_response("GOODBYE.", stop);

    client.start();

    client.send("READY");

    while (run) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    client.stop();
    return 0;
}
