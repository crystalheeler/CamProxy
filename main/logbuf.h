#pragma once
#include <string>
namespace api {
class Server;
}
namespace logbuf {
void install();
void attach(api::Server *srv);
std::string dump();
std::string previous();  // log ring contents from before the last reset (if it survived)
}  // namespace logbuf
