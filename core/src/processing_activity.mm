#include <Core/processing_activity.h>

#import <Foundation/Foundation.h>

ProcessingActivity::ProcessingActivity()
{
    @autoreleasepool
    {
        id token = [[NSProcessInfo processInfo] beginActivityWithOptions:NSActivityUserInitiatedAllowingIdleSystemSleep
                                                                  reason:@"Keep LiDAR processing responsive while the window is hidden"];
        token_ = (__bridge_retained void*)token;
    }
}

ProcessingActivity::~ProcessingActivity()
{
    @autoreleasepool
    {
        if (token_)
            [[NSProcessInfo processInfo] endActivity:(__bridge_transfer id)token_];
    }
}
