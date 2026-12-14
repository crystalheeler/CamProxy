#pragma once
#include <cstddef>
#include <string>
namespace api {
class Server;
}
namespace logbuf {
void install();
void attach(api::Server *srv);
std::string dump();
void raw(const char *s, size_t n);  // append without locks or forwarding (hang watchdog)
std::string previous();  // log ring contents from before the last reset (if it survived)
}  // namespace logbuf
