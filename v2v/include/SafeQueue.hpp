// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

#ifndef SAFEQUEUE_H
#define SAFEQUEUE_H

#include <queue>
#include <mutex>
#include <condition_variable>

/**
 * @file SafeQueue.h
 * @brief Thread-safe queue implementation for producer–consumer scenarios.
 *
 * This class provides a minimal thread-safe wrapper around `std::queue`
 * using a mutex and condition variable for synchronization.
 *
 * It is designed for use in multi-threaded environments where one or more
 * producer threads enqueue items while one or more consumer threads
 * dequeue them.
 *
 * Based on a response to a StackOverflow question by `ChewOnThis_Trident`
 * on April 18, 2013.
 *
 * Reference:
 * https://stackoverflow.com/questions/15278343/c11-thread-safe-queue
 * (Link valid as of Dec. 19, 2024)
 *
 * @tparam T Type of elements stored in the queue.
 */
template<class T>
class SafeQueue {

public:

    /**
     * @brief Construct an empty SafeQueue.
     *
     * Initializes the internal queue, mutex, and condition variable.
     */
    SafeQueue() : q(), m(), c() {}

    /**
     * @brief Default destructor.
     */
    ~SafeQueue() = default;

    /**
     * @brief Add an element to the queue.
     *
     * This function acquires the internal mutex, pushes the element into
     * the queue, and notifies one waiting thread that new data is available.
     *
     * Typically used by producer threads.
     *
     * @param t Element to be added to the queue.
     */
    void enqueue(T t) {
        std::lock_guard<std::mutex> lock(m);
        q.push(t);
        c.notify_one();
    }

    /**
     * @brief Remove and return the next element from the queue.
     *
     * This function blocks until an element becomes available. If the queue
     * is empty, the calling thread waits on the condition variable.
     *
     * This method should generally be avoided in favor of `try_dequeue()`
     * when non-blocking behavior is desired.
     *
     * @return The dequeued element.
     */
    [[maybe_unused]] T dequeue() {
        std::unique_lock<std::mutex> lock(m);

        while (q.empty()) {
            c.wait(lock);
        }

        T val = q.front();
        q.pop();
        return val;
    }

    /**
     * @brief Attempt to remove an element from the queue without blocking.
     *
     * This function acquires the mutex and checks whether the queue contains
     * an element. If so, the element is removed and stored in `result`.
     *
     * If the queue is empty, the function returns immediately.
     *
     * @param result Reference where the dequeued element will be stored.
     * @return True if an element was dequeued, false if the queue was empty.
     */
    bool try_dequeue(T& result) {
        std::lock_guard<std::mutex> lock(m);

        if (q.empty())
            return false;

        result = q.front();
        q.pop();
        return true;
    }

private:

    /**
     * @brief Underlying queue storing the elements.
     */
    std::queue<T> q;

    /**
     * @brief Mutex protecting access to the queue.
     */
    mutable std::mutex m;

    /**
     * @brief Condition variable used to notify waiting threads
     * when new elements are added to the queue.
     */
    std::condition_variable c;
};

#endif //SAFEQUEUE_H