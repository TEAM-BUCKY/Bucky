#pragma once

#include <string>
#include <vector>

struct TestContext;

namespace sim {

void firmware_reboot();

struct Program {
    const char* name;
    void (*test)(const TestContext&);
};

std::vector<std::string> program_names();
const char* run_test_symbol();
void start_program(const std::string& name);

}
