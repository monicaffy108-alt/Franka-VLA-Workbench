// Copyright 2026 The RPent Authors. Apache-2.0.
#include "network_priority.hpp"
#include <cassert>
using namespace pi05;
void put(const fs::path& p, const std::string& value) {
  fs::create_directories(p.parent_path()); std::ofstream(p) << value;
}
int main() {
  char path[] = "/tmp/rpent-network-test-XXXXXX";
  const auto tmp = mkdtemp(path); assert(tmp); const fs::path root(tmp);
  const auto proc=root/"proc", sys=root/"sys";
  put(proc/"net/route", "Iface Destination Gateway Flags RefCnt Use Metric Mask\neth0 000010AC 00000000 0001 0 0 0 00FFFFFF\n");
  put(sys/"class/net/eth0/device/msi_irqs/151", "msix");
  put(sys/"class/net/eth0/queues/rx-0/rps_cpus", "00000");
  put(proc/"irq/151/effective_affinity_list", "15");
  auto thread=[&](int id,const std::string& name) {
    put(proc/std::to_string(id)/"comm", name);
    std::string stat=std::to_string(id)+" ("+name+") S";
    for(int i=1;i<=19;++i) stat+=" "+std::to_string(i==6?0x00200000:i);
    put(proc/std::to_string(id)/"stat",stat);
  };
  thread(10,"ksoftirqd/15"); thread(11,"irq/151-eth0"); thread(12,"other");
  auto discovered=discover_network_threads("172.16.0.60",proc,sys);
  assert(discovered.threads.size()==2 && discovered.interface=="eth0");
  std::map<int,Scheduling> values{{10,{SCHED_OTHER,0}},{11,{SCHED_FIFO,50}}};
  auto get=[&](int tid){return values.at(tid);};
  bool rejected=false;
  try {require_network_priority(discovered,proc,get);} catch(const std::runtime_error&){rejected=true;}
  assert(rejected && values[10].policy==SCHED_OTHER && values[11].priority==50);
  values[10]={SCHED_FIFO,maximum_fifo_priority()}; values[11]=values[10];
  require_network_priority(discovered,proc,get);
  const auto lock=root/"lock"; put(lock,""); chmod(lock.c_str(),0644);
  {
    NetworkPriorityLock owner(lock,geteuid());
    rejected=false;
    try {NetworkPriorityLock duplicate(lock,geteuid());} catch(const std::runtime_error&){rejected=true;}
    assert(rejected);
  }
  {NetworkPriorityLock released(lock,geteuid());}
  put(sys/"class/net/eth0/queues/rx-0/rps_cpus","00001");
  rejected=false;
  try {discover_network_threads("172.16.0.60",proc,sys);} catch(const std::runtime_error&){rejected=true;}
  assert(rejected);
  put(sys/"class/net/eth0/queues/rx-0/rps_cpus","00000");
  put(proc/"irq/151/effective_affinity_list","0-19");
  rejected=false;
  try {discover_network_threads("172.16.0.60",proc,sys);} catch(const std::runtime_error&){rejected=true;}
  assert(rejected);
  put(proc/"irq/151/effective_affinity_list","15");
  // Drivers without a threaded IRQ still require the IRQ CPU's softirq thread.
  fs::remove_all(proc/"11");
  assert(discover_network_threads("172.16.0.60",proc,sys).threads.size()==1);
  thread(11,"irq/151-eth0");
  // A userspace process can forge comm, but must never be elevated by name.
  put(proc/"11/stat","11 (irq/151-eth0) S 1 2 3 4 5 0 7 8 9 10 11 12 13 14 15 16 17 18 19");
  rejected=false;
  try {discover_network_threads("172.16.0.60",proc,sys);} catch(const std::runtime_error&){rejected=true;}
  assert(rejected);
  thread(11,"irq/151-eth0");
  put(proc/"net/route","Iface Destination Gateway Flags RefCnt Use Metric Mask\neth0 00000000 00000000 0001 0 0 0 00000000\n");
  rejected=false;
  try {discover_network_threads("172.16.0.60",proc,sys);} catch(const std::runtime_error&){rejected=true;}
  assert(rejected);
  fs::remove_all(root);
}
