#include "turtlelib/angle.hpp"
#include<print>
#include<iostream>
#include<string>
#include <limits>

int main(){
    //process user inputs
    while (true) {
        auto angle = 0.0;
        auto type = std::string{"rad"};
        std::cout << "Enter an angle: <angle> <deg|rad>, (CTRL-D to exit)\n";

        //handle bad inputs or EOF character
        // ############################ Begin_Citation [1] ############################
        if (!(std::cin >> angle >> type)) {
        // ############################ End_Citation [1]  #############################
            if (std::cin.eof()){
                return 0;
            }
            else {
                // ############################ Begin_Citation [1] ############################
                std::cin.clear();
                std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
                // ############################ End_Citation [1]  #############################
                std::println("Invalid input: please enter <angle> <deg|rad>, (CTRL-D to exit)\n");
                continue;
            }
        }

        //proccess normal inputs
        if (type == std::string("rad")){
            auto norm_angle = turtlelib::normalize_angle(angle);
            auto conv_angle = turtlelib::rad2deg(norm_angle);
            std::println("{} {} is {} deg.\n", angle, type, conv_angle);
        }
        if (type == std::string("deg")) {
            auto conv_angle = turtlelib::deg2rad(angle);
            auto norm_angle = turtlelib::normalize_angle(conv_angle);
            std::println("{} {} is {} rad.\n", angle, type, norm_angle);
        }
    }
    return 0;
}