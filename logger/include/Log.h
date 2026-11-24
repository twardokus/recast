// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

//
// Created by Geoff Twardokus on 2/17/24.
//

#ifndef V2VERIFIER_LOG_H
#define V2VERIFIER_LOG_H

#include <fstream>
#include <mutex>
#include <string>

/**
 * Logging functionality
 */
namespace Logger {

    /**
     *  Levels of severity for log messages
     */
    enum Level {
        Fatal,
        Error,
        Warning,
        Info
    };

    /**
     * Start logging
     *
     * @param filepath filepath to save the current log
     */
    void startLog(std::string_view filepath);

    /**
     * Log an event
     *
     * @param l Logger::Level to record the message
     * @param message log message to record
     */
    void log(Level l, std::string_view message);

    /**
     * Log a fatal error
     *
     * @param message error message
     */
    void logFatal(std::string_view message);

    /**
     * Log an error
     *
     * @param message error message
     */
    void logError(std::string_view message);

    /**
     * Log a warning
     *
     * @param message warning message
     */
    void logWarning(std::string_view message);

    /**
     * Log an informational message
     *
     * @param message log message
     */
    void logInfo(std::string_view message);

    /**
     * Class to instantiate a log
     */
    class Log {
    public:
        /**
         * Constructor
         *
         * @param filepath file to write the log
         */
        Log(std::string_view filepath);

        /**
         * Log a message
         *
         * @param l Log::Level to use for the message
         * @param message log message
         */
        void addLog(Level l, std::string_view message);

        /**
         * Destructor
         */
        ~Log();

    private:
        std::ofstream logfile;
        std::string levels[4] = {"Fatal", "Error", "Warning", "Info"};
    };



};


#endif //V2VERIFIER_LOG_H
