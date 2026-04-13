#include <parser/ArgumentParser.hpp>
#include <client/udp.hpp>

#include <iostream>

std::string callback(const std::string& str) {
    std::cout << "New message from server : " << str << std::endl;
    return "";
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

    client.start();

    client.send("READY");
    return 0;
}
