#include "tg_build.h"
#include "app/orchestrator.h"
#include "hal/common/system_monitor.h"

extern "C" void app_main() {
    tg::SystemMonitor::captureHeapAtEntry();
    tg::Orchestrator::instance().begin();
}
