// Parse with the installed Fast DDS implementation before launching any participant.
#include <fastdds/dds/domain/DomainParticipantFactory.hpp>
#include <fastdds/rtps/transport/UDPv4TransportDescriptor.h>
#include <nlohmann/json.hpp>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <vector>

int main(int argc,char** argv) {
  using namespace eprosima::fastdds::dds;
  try {
    if (argc!=2) throw std::runtime_error("DDS_PROFILE_PATH_REQUIRED");
    setenv("FASTRTPS_DEFAULT_PROFILES_FILE",argv[1],1);
    auto factory=DomainParticipantFactory::get_instance();
    if (factory->load_XML_profiles_file(argv[1])!=ReturnCode_t::RETCODE_OK)
      throw std::runtime_error("DDS_PROFILE_PARSE_FAILED");
    factory->load_profiles();
    const auto qos=factory->get_default_participant_qos();
    const auto& transports=qos.transport();
    if (transports.use_builtin_transports || transports.user_transports.size()!=1)
      throw std::runtime_error("DDS_PROFILE_NOT_EXCLUSIVE_UDP");
    const auto udp=std::dynamic_pointer_cast<eprosima::fastdds::rtps::UDPv4TransportDescriptor>(transports.user_transports.front());
    if (!udp || udp->interfaceWhiteList!=std::vector<std::string>{"127.0.0.1"})
      throw std::runtime_error("DDS_PROFILE_NOT_LOOPBACK_ONLY");
    const auto& builtin=qos.wire_protocol().builtin;
    if (builtin.metatrafficUnicastLocatorList.empty() || !builtin.metatrafficMulticastLocatorList.empty() || builtin.initialPeersList.empty())
      throw std::runtime_error("DDS_PROFILE_DISCOVERY_MISMATCH");
    std::cout<<nlohmann::json{{"passed",true},{"transport","UDPv4"},{"loopback_only",true}}.dump()<<'\n';
    return 0;
  } catch (const std::exception& error) {
    std::cout<<nlohmann::json{{"passed",false},{"error",error.what()}}.dump()<<'\n';return 2;
  }
}
