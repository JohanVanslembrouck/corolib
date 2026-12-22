/**
* @file iorfile.cc
* @brief
*
* @author Johan Vanslembrouck
*/

#include <iostream>
#include <fstream>

#include "iorfile.hh"

void saveServerAddress(const char *ior)
{
    std::string str(ior);
    //std::cout << "serverAddress = " << str << std::endl;

    if (std::ofstream output{ "serverAddress.txt", std::ios::out })
    {
        output << str << std::endl;
    }
    else
    {
        std::cerr << "File serverAddress.txt could not be opened\n";
        std::exit(EXIT_FAILURE);
    }
}

std::string readServerAddress(const char *path)
{
    std::string serverAddressStr{};

    if (std::ifstream input{ path, std::ios::in })
    {
        while (input >> serverAddressStr)
        {
            std::cout << serverAddressStr << std::endl;
        }
    }

    return serverAddressStr;
}
