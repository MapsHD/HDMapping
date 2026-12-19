#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "downsample_core.h"

struct Histogram
{
    std::vector<double> edges;
    std::vector<double> plot_buckets;
    std::vector<uint64_t> buckets;
    std::vector<uint64_t> points;
};

Histogram make_histogram(const Downsample::Base& base, double ratio);

double percent(uint64_t part, uint64_t whole);

double gigabytes(uint64_t bytes);

double megabytes(uint64_t bytes);

void print_usage(const std::string& title, const char* program);

int run_console(const std::string& title, int argc, char** argv);
