
#ifndef DISABLE_SPDLOG
#include "logger.h"
#include <spdlog/sinks/stdout_color_sinks.h>

namespace coacd
{
    namespace logger
    {

        std::shared_ptr<spdlog::logger> get()
        {
            static std::shared_ptr<spdlog::logger> logger;
            if (!logger)
            {
                logger = spdlog::stdout_color_mt("CoACD");
                logger->set_level(spdlog::level::info);
            }
            return logger;
        }
    } // namespace log
}
#else
#include "logger.h"
#include <atomic>

namespace coacd
{
    namespace logger
    {
        namespace
        {
            std::atomic<Level> current_level{Level::info};
        }

        Level get_level()
        {
            return current_level.load(std::memory_order_relaxed);
        }

        void set_level(Level level)
        {
            current_level.store(level, std::memory_order_relaxed);
        }
    } // namespace logger
}
#endif
