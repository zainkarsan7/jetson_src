#pragma once
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <filesystem>
#include <fstream>
#include <cstring>

namespace hb_robot_skills::debug_fixture {
template<class T> T read(const std::filesystem::path& path) {
  std::ifstream in(path,std::ios::binary|std::ios::ate);
  if(!in) throw std::runtime_error("Missing fixture: "+path.string());
  const auto size=in.tellg();
  if(size<=0 || size>1024LL*1024*1024) throw std::runtime_error("Invalid CDR size: "+path.string());
  rclcpp::SerializedMessage bytes(static_cast<size_t>(size));
  auto& buffer=bytes.get_rcl_serialized_message();buffer.buffer_length=static_cast<size_t>(size);
  in.seekg(0);in.read(reinterpret_cast<char*>(buffer.buffer),size);
  if(!in) throw std::runtime_error("Truncated fixture: "+path.string());
  T msg;rclcpp::Serialization<T>().deserialize_message(&bytes,&msg);return msg;
}
template<class T> void write(const std::filesystem::path& path,const T& msg) {
  rclcpp::SerializedMessage bytes;rclcpp::Serialization<T>().serialize_message(&msg,&bytes);
  const auto& b=bytes.get_rcl_serialized_message();std::ofstream out(path,std::ios::binary);
  out.write(reinterpret_cast<const char*>(b.buffer),b.buffer_length);
  if(!out) throw std::runtime_error("Could not save: "+path.string());
}
inline std::string quoted(const std::string& value) {
  std::string out="\"";
  for(const auto c:value) {
    if(c=='\\'||c=='\"') {out+='\\';out+=c;}
    else if(c=='\n') out+="\\n";else if(c=='\r') out+="\\r";
    else if(c=='\t') out+="\\t";else if(static_cast<unsigned char>(c)>=32) out+=c;
  }
  return out+'"';
}
}
