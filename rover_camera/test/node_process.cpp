#include "node_process.hpp"

#include <chrono>
#include <csignal>
#include <cstdlib>
#include <spawn.h>
#include <stdexcept>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>

NodeProcess::NodeProcess(const std::string& executable_)
{
    std::string home = (std::filesystem::temp_directory_path() / "rover_camera_test_XXXXXX").string();
    if (mkdtemp(home.data()) == nullptr)
    {
        throw std::runtime_error("Could not create a temporary folder");
    }
    _home = home;

    std::string homeVariable = "HOME=" + home;
    std::vector<char*> environment;
    for (char** variable = environ; *variable != nullptr; ++variable)
    {
        if (!std::string(*variable).starts_with("HOME="))
        {
            environment.push_back(*variable);
        }
    }
    environment.push_back(homeVariable.data());
    environment.push_back(nullptr);

    std::string executable = executable_;
    std::vector<char*> arguments = {executable.data(), nullptr};
    if (posix_spawn(&_pid, executable.c_str(), nullptr, nullptr, arguments.data(), environment.data()) != 0)
    {
        _pid = -1;
        std::filesystem::remove_all(_home);
        throw std::runtime_error("Could not start " + executable_);
    }
}

NodeProcess::~NodeProcess(void)
{
    if (this->isRunning())
    {
        kill(_pid, SIGINT);
        for (int i = 0; i < 50 && this->isRunning(); ++i)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
    if (this->isRunning())
    {
        kill(_pid, SIGKILL);
        waitpid(_pid, nullptr, 0);
    }

    std::error_code error;
    std::filesystem::remove_all(_home, error);
}

bool NodeProcess::isRunning(void)
{
    if (_pid > 0 && waitpid(_pid, nullptr, WNOHANG) != 0)
    {
        _pid = -1;
    }
    return _pid > 0;
}

const std::filesystem::path& NodeProcess::getHome(void) const
{
    return _home;
}
