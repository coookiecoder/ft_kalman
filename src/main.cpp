#include <parser/ArgumentParser.hpp>
#include <client/udp.hpp>

#define RL_CULL_DISTANCE_FAR 100000.0

#include <raylib.h>

#include <iostream>
#include <optional>
#include <sstream>
#include <mutex>

#include "KalmanFilter3D.hpp"

Eigen::Vector3d position;
Eigen::Vector3d gps_position;
bool has_gps = false;
double speed;
Eigen::Vector3d acceleration;
Eigen::Vector3d direction;
bool fast = false;
bool display = false;
std::vector<Vector3> trajectory;
constexpr size_t maxTrajectoryPoints = 100000;
constexpr float scale = 100.0f;
std::mutex mutex;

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

double filteredX = 0.0;
double filteredY = 0.0;
double filteredZ = 0.0;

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

    filteredX = kf.x(0);
    filteredY = kf.x(3);
    filteredZ = kf.x(6);

    std::string result = std::to_string(filteredX) + " " + std::to_string(filteredY) + " " + std::to_string(filteredZ);

    if (display) {
        const Vector3 currentPos = {static_cast<float>(filteredX) / scale, static_cast<float>(filteredZ) / scale, static_cast<float>(filteredY) / scale};

	std::lock_guard lock(mutex);
        trajectory.push_back(currentPos);

        if (trajectory.size() > maxTrajectoryPoints) {
            trajectory.erase(trajectory.begin());
        }
    }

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
    parser.add_optional_bool("--display", display);

    parser.parse(argc, argv);

    std::optional<Camera3D> camera;

    if (display) {
        std::cout << "Display mode enabled" << std::endl;
        InitWindow(800, 450, "Raylib 3D Test");

        camera.emplace();
        camera->position = (Vector3){ 10.0f, 10.0f, 10.0f };
        camera->target = (Vector3){ 0.0f, 0.0f, 0.0f };
        camera->up = (Vector3){ 0.0f, 1.0f, 0.0f };
        camera->fovy = 45.0f;
        camera->projection = CAMERA_PERSPECTIVE;


        SetTargetFPS(60);
    }

    std::cout << "starting listening on ip : " << ip << " and port : " << port << std::endl;
    cookie::client::udp client(ip.c_str(), port);

    client.map_default(callback);
    client.map_response("MSG_END", compute);
    client.map_response("GOODBYE.", stop);

    client.start();

    client.send("READY");

    while (run && (!display || !WindowShouldClose())) {
        if (display) {
            const Vector3 kfPos = { static_cast<float>(filteredX) / scale, static_cast<float>(filteredZ) / scale, static_cast<float>(filteredY) / scale };
            const Vector3 camPos = { static_cast<float>(filteredX) / scale + 50.0f, static_cast<float>(filteredZ) / scale + 50.0f, static_cast<float>(filteredY) / scale + 50.0f };

            // Make the camera follow the filtered point
            camera->target = kfPos;
            camera->position = camPos;
            // UpdateCamera(&(*camera), CAMERA_THIRD_PERSON);

            BeginDrawing();
            ClearBackground(BLACK);

            BeginMode3D(*camera);

            // Draw a grid centered near the current position so it's visible
            DrawGrid(1000, 5.0f);

            {
                std::lock_guard lock(mutex);
                if (trajectory.size() > 1) {
                    for (size_t i = 0; i < trajectory.size() - 1; i++) {
                        DrawLine3D(trajectory[i], trajectory[i + 1], LIME); // Draw line segment in Lime color
                    }
                }
            }

            DrawSphere(kfPos, 1.0f, BLUE);     // Kalman Filtered

            EndMode3D();

            // Status Text
            DrawRectangle(10, 10, 350, 90, Fade(SKYBLUE, 0.5f));
            DrawText(TextFormat("KF X: %.2f", filteredX), 20, 20, 20, WHITE);
            DrawText(TextFormat("KF Y: %.2f", filteredY), 20, 45, 20, WHITE);
            DrawText(TextFormat("KF Z: %.2f", filteredZ), 20, 70, 20, WHITE);

            EndDrawing();
        }
    }

    if (display)
        CloseWindow();

    client.stop();
    return 0;
}
