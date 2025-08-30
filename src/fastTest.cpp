#include "telloComunication.hpp"
#include "telloInterface.hpp"
#include <iostream>

int main() {
    tello::interface ifc;

    if (ifc.begin(true) != 0) {
        std::cerr << "Error init\n";
        return 1;
    }
    if (ifc.connect() != 0) {
        std::cerr << "Error command mode\n";
        return 1;
    }

    // Stream ON (aspetta ACK)
    ifc.setAck(false);
    ifc.video_on();
    ifc.waitAck();
    std::this_thread::sleep_for(std::chrono::seconds(10));

    // TAKEOFF (aspetta ACK!)
    std::cout << "TAKE OFF...\n";
    ifc.setAck(false);
    ifc.takeoff();
    ifc.waitAck();

    // Switch camera (solo EDU) — fai sempre setAck/attendi
    ifc.setAck(false);
    ifc.switchCamera();
    ifc.waitAck();
    std::this_thread::sleep_for(std::chrono::seconds(10));

    ifc.setAck(false);
    ifc.switchCamera();
    ifc.waitAck();
    std::this_thread::sleep_for(std::chrono::seconds(10));

    std::cout << "Go forward...\n";
    ifc.setAck(false);
    ifc.forward(0.8f);
    ifc.waitAck();
    std::this_thread::sleep_for(std::chrono::seconds(5));

    std::cout << "Go UP...\n";
    ifc.setAck(false);
    ifc.up(0.5f);
    ifc.waitAck();
    std::this_thread::sleep_for(std::chrono::seconds(8));

    std::cout << "Go DOWN...\n";
    ifc.setAck(false);
    ifc.down(0.3f);
    ifc.waitAck();
    std::this_thread::sleep_for(std::chrono::seconds(8));

    std::cout << "Go back...\n";
    ifc.setAck(false);
    ifc.back(0.8f);
    ifc.waitAck();
    std::this_thread::sleep_for(std::chrono::seconds(5));

    std::cout << "Go right...\n";
    ifc.setAck(false);
    ifc.right(0.4f);
    ifc.waitAck();
    std::this_thread::sleep_for(std::chrono::seconds(5));

    std::cout << "Go left...\n";
    ifc.setAck(false);
    ifc.left(0.4f);
    ifc.waitAck();
    std::this_thread::sleep_for(std::chrono::seconds(5));

    std::cout << "Spin CW...\n";
    ifc.setAck(false);
    ifc.turn_cw(180);
    ifc.waitAck();
    std::this_thread::sleep_for(std::chrono::seconds(5));

    std::cout << "Spin CCW...\n";
    ifc.setAck(false);
    ifc.turn_ccw(180);
    ifc.waitAck();
    std::this_thread::sleep_for(std::chrono::seconds(5));

    std::cout << "LANDING...\n";
    ifc.setAck(false);
    ifc.land();
    ifc.waitAck();

    std::cout << "...THANK YOU FOR FLYING WITH US...\n";
    std::cout << "...WE HOPE TO SEE YOU SOON AGAIN WITH US...\n";
    std::this_thread::sleep_for(std::chrono::seconds(5));

    ifc.close();
    return 0;
}

/*
    std::cout << "MANUAL GO FORWARD.\n";
    for(int i = 0 ;i <= 50; i++){
        ifc.move(0, 30, 0, 0);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));    
    }
    std::cout << "MANUAL GO FORWARD END\n";

    std::cout << "MANUAL SPIN..\n";
    for(int i = 0 ;i <= 20; i++){
        ifc.move(0, 0, 0, 50);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));    
    }
    std::cout << "MANUAL SPIN END\n";
*/
