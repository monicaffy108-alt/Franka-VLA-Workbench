// Copyright 2026 The RPent Authors. Apache-2.0.
#pragma once
#include <arpa/inet.h>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <unistd.h>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include "thread_placement.hpp"

namespace pi05 {
namespace fs = std::filesystem;
inline std::string read_text(const fs::path& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot read " + path.string());
  std::string text; std::getline(in, text); return text;
}
inline bool decimal(const std::string& value) {
  return !value.empty() && value.find_first_not_of("0123456789") == std::string::npos;
}
inline std::string fci_interface(const std::string& ip, const fs::path& proc) {
  in_addr address{};
  if (inet_pton(AF_INET, ip.c_str(), &address) != 1)
    throw std::runtime_error("FCI priority setup requires an IPv4 robot address");
  std::ifstream routes(proc / "net/route");
  if (!routes) throw std::runtime_error("cannot read IPv4 routing table");
  std::string line, selected; unsigned best = 0; bool found = false;
  std::getline(routes, line);
  while (std::getline(routes, line)) {
    std::istringstream row(line); std::string nic, dst, gateway, flags, ref, use, metric, mask;
    if (!(row >> nic >> dst >> gateway >> flags >> ref >> use >> metric >> mask)) continue;
    const auto bits = std::stoul(mask, nullptr, 16);
    if (!(std::stoul(flags, nullptr, 16) & 1) ||
        (address.s_addr & bits) != std::stoul(dst, nullptr, 16)) continue;
    const unsigned specificity = __builtin_popcount(static_cast<unsigned>(bits));
    if (!found || specificity > best) { selected = nic; best = specificity; found = true; }
    else if (specificity == best && selected != nic)
      throw std::runtime_error("ambiguous FCI route; configure a dedicated robot interface");
  }
  if (!found || selected == "lo" || best == 0)
    throw std::runtime_error("FCI priority setup requires a dedicated non-default IPv4 route");
  return selected;
}
struct NetworkThread {
  int tid; std::string name, start;
};
inline std::string thread_start(int tid, const fs::path& proc) {
  const auto stat = read_text(proc / std::to_string(tid) / "stat");
  const auto end = stat.rfind(')');
  if (end == std::string::npos) throw std::runtime_error("invalid thread identity");
  std::istringstream fields(stat.substr(end + 2)); std::string field;
  for (int i = 0; i <= 19; ++i)
    if (!(fields >> field)) throw std::runtime_error("incomplete thread identity");
  return field;
}
struct NetworkThreads {
  std::string interface;
  std::map<int, int> irq_cpus;
  std::vector<NetworkThread> threads;
};
inline NetworkThreads discover_network_threads(const std::string& ip,
    const fs::path& proc = "/proc", const fs::path& sys = "/sys") {
  NetworkThreads result; result.interface = fci_interface(ip, proc);
  const auto irqs = sys / "class/net" / result.interface / "device/msi_irqs";
  if (!fs::is_directory(irqs)) throw std::runtime_error("FCI NIC must expose MSI IRQs");
  const auto queues = sys / "class/net" / result.interface / "queues";
  for (const auto& queue : fs::directory_iterator(queues)) {
    const auto rps = queue.path() / "rps_cpus";
    if (fs::exists(rps) && read_text(rps).find_first_not_of("0,") != std::string::npos)
      throw std::runtime_error("FCI priority setup requires RPS disabled on the dedicated NIC");
  }
  std::set<std::string> required_softirq;
  for (const auto& entry : fs::directory_iterator(irqs)) {
    const auto irq = entry.path().filename().string();
    if (!decimal(irq)) continue;
    const auto cpu = read_text(proc / "irq" / irq / "effective_affinity_list");
    if (!decimal(cpu)) throw std::runtime_error("FCI IRQ must have one effective CPU, not " + cpu);
    result.irq_cpus.emplace(std::stoi(irq), std::stoi(cpu));
    required_softirq.insert("ksoftirqd/" + cpu);
  }
  if (result.irq_cpus.empty()) throw std::runtime_error("no FCI MSI IRQs found");
  std::set<std::string> seen_softirq;
  for (const auto& entry : fs::directory_iterator(proc)) {
    const auto id = entry.path().filename().string(); if (!decimal(id)) continue;
    std::ifstream comm(entry.path() / "comm"); std::string name;
    if (!std::getline(comm, name)) continue;
    bool selected = required_softirq.count(name);
    if (selected) seen_softirq.insert(name);
    for (const auto& irq : result.irq_cpus)
      if (name.rfind("irq/" + std::to_string(irq.first) + "-", 0) == 0) selected = true;
    if (selected) {
      const auto stat = read_text(entry.path() / "stat");
      std::istringstream fields(stat.substr(stat.rfind(')') + 2)); std::string flags;
      for (int i = 0; i <= 6; ++i) fields >> flags;
      if (!(std::stoul(flags) & 0x00200000))
        throw std::runtime_error("refusing non-kernel thread named " + name);
      result.threads.push_back({std::stoi(id), name, thread_start(std::stoi(id), proc)});
    }
  }
  // Some network drivers run their IRQ without a dedicated irq/<n> thread.
  // Always include the actual CPU's ksoftirqd; do not invent missing threads.
  if (seen_softirq != required_softirq) throw std::runtime_error("FCI softirq threads not found");
  return result;
}
struct Scheduling { int policy; int priority; };
inline Scheduling thread_scheduling(int tid) {
  sched_param param{}; const int policy = sched_getscheduler(tid);
  if (policy < 0 || sched_getparam(tid, &param))
    throw std::runtime_error("cannot inspect network thread scheduler");
  return {policy, param.sched_priority};
}

// Root prepares this lock once. Both the admin helper and the unprivileged
// bridge lock the same inode; no scheduler changes are allowed during control.
class NetworkPriorityLock {
  int fd_{-1};
 public:
  explicit NetworkPriorityLock(const fs::path& path, uid_t owner = 0) {
    fd_ = open(path.c_str(), O_RDONLY | O_NOFOLLOW | O_CLOEXEC | O_NONBLOCK);
    if (fd_ < 0) throw std::runtime_error(
        "FCI network setup missing; run sudo /usr/bin/python3 "
        "robots/franka/fix_fci_network_priority.py --robot-ip <IP> --apply first");
    struct stat info{};
    if (fstat(fd_, &info) || !S_ISREG(info.st_mode) || info.st_uid != owner ||
        info.st_nlink != 1 || (info.st_mode & 0022) || flock(fd_, LOCK_EX | LOCK_NB)) {
      close(fd_); fd_ = -1;
      throw std::runtime_error("FCI network setup/control already active or lock is unsafe");
    }
  }
  ~NetworkPriorityLock() { if (fd_ >= 0) close(fd_); }
  NetworkPriorityLock(const NetworkPriorityLock&) = delete;
  NetworkPriorityLock& operator=(const NetworkPriorityLock&) = delete;
};

inline void require_network_priority(const NetworkThreads& network,
    const fs::path& proc = "/proc",
    const std::function<Scheduling(int)>& get = thread_scheduling) {
  const int priority = maximum_fifo_priority();
  for (const auto& thread : network.threads) {
    if (thread_start(thread.tid, proc) != thread.start)
      throw std::runtime_error("FCI thread identity changed during startup");
    const auto actual = get(thread.tid);
    if (actual.policy != SCHED_FIFO || actual.priority != priority)
      throw std::runtime_error("FCI network thread " + thread.name + " is not FIFO " +
          std::to_string(priority) + "; run sudo /usr/bin/python3 "
          "robots/franka/fix_fci_network_priority.py --robot-ip <IP> --apply first");
    std::cout << "FCI network verified " << network.interface << " tid=" << thread.tid
              << " " << thread.name << " SCHED_FIFO=" << priority << '\n';
  }
  for (const auto& irq : network.irq_cpus)
    if (read_text(proc / "irq" / std::to_string(irq.first) / "effective_affinity_list") != std::to_string(irq.second))
      throw std::runtime_error("FCI IRQ CPU changed during priority verification");
}

// Verification only: neither construction nor destruction changes kernel
// priorities. The administrator's settings persist until rollback or reboot.
class NetworkPriority {
  NetworkPriorityLock lock_;
 public:
  explicit NetworkPriority(const std::string& ip)
      : lock_("/run/lock/rpent-fci-network.lock") {
    require_network_priority(discover_network_threads(ip));
  }
};
} // namespace pi05
