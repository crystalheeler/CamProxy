#pragma once
#include <string>
namespace api {
class Server;
}
namespace logbuf {
void install();
void attach(api::Server *srv);
std::string dump();
}  // namespace logbuf
