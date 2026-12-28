#ifndef NODE_PROCESS_HPP
#define NODE_PROCESS_HPP

#include <filesystem>
#include <string>
#include <sys/types.h>

/**
 * @brief Runs a node in its own process, the same way ros2 launch does, with $HOME set to an empty temporary folder
 */
class NodeProcess
{
  public:
    explicit NodeProcess(const std::string& executable_);
    ~NodeProcess(void);

    NodeProcess(const NodeProcess&) = delete;
    NodeProcess& operator=(const NodeProcess&) = delete;

    /**
     * @return false if the node crashed or exited
     */
    bool isRunning(void);
    const std::filesystem::path& getHome(void) const;

  private:
    std::filesystem::path _home;
    pid_t _pid = -1;
};

#endif  // NODE_PROCESS_HPP
