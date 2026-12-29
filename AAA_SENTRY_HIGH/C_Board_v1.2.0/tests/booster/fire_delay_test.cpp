#include "rbt_fire_delay.h"
#include <assert.h>
#include <stdio.h>

using Monitor = Class_Fire_Delay;

static void Ready(Monitor &m, uint32_t now)
{
    m.On_Feedback(0U, -337.0f, now);
    m.On_Feedback(1U, 337.0f, now);
    m.Update(false, true, now);
}

int main()
{
    {
        Monitor m;
        Ready(m, 100U);
        m.Update(true, true, 101U);
        assert(m.State == Monitor::WAITING);
        m.Update(true, true, 105U); // held request must not restart the clock
        m.On_Feedback(0U, -330.0f, 106U);
        assert(m.State == Monitor::WAITING); // strict <, not <=
        m.On_Feedback(1U, 329.9f, 110U);
        assert(m.State == Monitor::DETECTED && m.Delay_ms == 9U);
        assert(m.Command_Tick_ms == 101U && m.Detected_Wheel == 2U);
        m.On_Feedback(0U, -320.0f, 115U);
        m.Update(true, false, 120U);
        assert(m.Delay_ms == 9U && m.Detect_Tick_ms == 110U);
        assert(m.Request_Count == 1U); // result stays latched
        Ready(m, 150U);
        m.Update(true, true, 151U);
        assert(m.State == Monitor::WAITING && m.Delay_ms == UINT32_MAX);
        m.Update(false, true, 152U); // a short pulse can finish later
        m.On_Feedback(0U, -329.0f, 156U);
        assert(m.State == Monitor::DETECTED && m.Delay_ms == 5U);
        assert(m.Detected_Wheel == 1U && m.Request_Count == 2U);
    }
    {
        Monitor m;
        m.Update(true, true, 10U); // missing feedback
        assert(m.State == Monitor::NOT_READY);
        Ready(m, 20U);
        m.On_Feedback(0U, -329.0f, 20U);
        m.Update(true, true, 21U); // low before request is not a shot
        assert(m.State == Monitor::NOT_READY && m.Delay_ms == UINT32_MAX);
        m.On_Feedback(0U, -337.0f, 22U);
        m.Update(true, true, 23U);
        assert(m.State == Monitor::NOT_READY); // no late arming mid-request
    }
    {
        Monitor m;
        Ready(m, 0U);
        m.Update(true, true, 21U); // stale starting baseline
        assert(m.State == Monitor::NOT_READY);
        Ready(m, 30U);
        m.Update(true, false, 31U); // motor output disabled
        assert(m.State == Monitor::NOT_READY);
        Ready(m, 40U);
        m.Update(true, true, 41U);
        m.Update(true, false, 42U); // stop/brake must not look like a shot
        m.On_Feedback(0U, -320.0f, 43U);
        assert(m.State == Monitor::CANCELLED && m.Delay_ms == UINT32_MAX);
    }
    {
        Monitor m;
        Ready(m, 100U);
        m.Update(true, true, 101U);
        m.On_Feedback(0U, -337.0f, 115U);
        m.Update(true, true, 121U); // other wheel went offline
        assert(m.State == Monitor::FEEDBACK_LOST);
        m.On_Feedback(1U, 320.0f, 122U);
        assert(m.State == Monitor::FEEDBACK_LOST && m.Delay_ms == UINT32_MAX);
    }
    {
        Monitor m;
        Ready(m, 0U);
        m.Update(true, true, 0U);
        for (uint32_t t = 1U; t <= 1000U; ++t) {
            m.On_Feedback(0U, -337.0f, t);
            m.On_Feedback(1U, 337.0f, t);
            m.Update(true, true, t);
        }
        assert(m.State == Monitor::TIMEOUT && m.Delay_ms == UINT32_MAX);
    }
    {
        Monitor m;
        Ready(m, UINT32_MAX - 5U);
        m.Update(true, true, UINT32_MAX - 4U);
        m.On_Feedback(0U, -329.0f, 3U);
        assert(m.State == Monitor::DETECTED && m.Delay_ms == 8U);
    }
    puts("fire_delay_test: all cases passed");
}
