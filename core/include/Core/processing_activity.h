#pragma once

//! Prevent App Nap for the GUI lifetime on macOS while allowing idle system sleep.
class ProcessingActivity
{
public:
#ifdef __APPLE__
    ProcessingActivity();
    ~ProcessingActivity();
#else
    ProcessingActivity() = default;
#endif
    ProcessingActivity(const ProcessingActivity&) = delete;
    ProcessingActivity& operator=(const ProcessingActivity&) = delete;

#ifdef __APPLE__
private:
    void* token_ = nullptr;
#endif
};
