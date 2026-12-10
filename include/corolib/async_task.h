/**
 * @file async_task.h
 * @brief
 * async_task<TYPE> defines an eager awaitable type: its promise_type::initial_suspend function returns std::suspend_never{}.
 * async_ltask<TYPE> defines a lazy awaitable type: its promise_type::initial_suspend function returns std::suspend_always{}.
 * (See the note below for an explanation of eager and lazy.)
 * 
 * Both types include a promise_type, so they can be used as the return type of a coroutine.
 * 
 * Both types also define operator co_await, so that another coroutine can co_await the async_task<TYPE> or async_ltask<TYPE> object.
 * The TYPE in async_task<TYPE> or async_ltask<TYPE> corresponds to the "real" return type of the coroutine
 * (the type the user is interested in).
 * 
 * Eager versus lazy
 * 1) In an eager start coroutine, the coroutine passes the initial suspension point
 *    and enters immediately the user-written part of the coroutine.
 * 2) In a lazy start coroutine, the coroutine is suspended at the initial suspension point;
 *    the application has to call co_await on the coroutine return object to enter the user-written part of the coroutine.
 * 
 * 
 * @author Johan Vanslembrouck
 */

 /**
 Class hierarchy
 ===============

                    template<typename TYPE>                             
                    struct promise_task_type                            
                                ^
                                |
                                |
             ----------------------------------------
             |                                      |
             |                                      |
    template<typename TYPE>             template<typename TYPE>
    struct async_task::promise_type     struct async_ltask::promise_type


                    template<>
                    struct promise_task_type<void>
                                ^
                                |
                                |
             ----------------------------------------
             |                                      |
             |                                      |
    template<>                          template<>
    struct async_task::promise_type     struct async_ltask::promise_type



                     (class async_base)     (optional: a C++ concept can be used instead)
                             ^
                             |
                             |
                     template<typename TYPE>
                     class async_task_base
                             ^
                             |
                             |
             ----------------------------------
             |               |                |
             |               |                |
     template<typename TYPE> |        template<typename TYPE>
     class async_task        |          class async_ltask
                             |
                             |
             ----------------------------------
             |                                |
             |                                |
     template<>                          template<>
     class async_task<void>              class async_ltask<void>

 */

#ifndef _ASYNC_TASK_H_
#define _ASYNC_TASK_H_

#include <coroutine>
#include <exception>
#include <assert.h>

#if USE_IN_MT_APPS
#include <atomic>
#endif

#include "print.h"
#include "tracker.h"
#include "semaphore.h"
#include "when_all_counter.h"
#include "when_any_one.h"

#include "config.h"

#if USE_ASYNC_BASE
#include "async_base.h"
#endif

// Some compilers require the copy or move constructor to be present
// to be able to return an object from get_return_object().
// For other compilers (MSVC, g++11) DECLARE_MOVE_CONSTRUCTORS_AS_DELETED can be set to 1.
// However, if applications make use of assignments,
// e.g. as in: tasks[i] = std::move(clientTask());
// set the next two compiler directives to 0
#define DECLARE_MOVE_CONSTRUCTORS_AS_DELETED 0
#define DECLARE_MOVE_ASSIGMENT_OPERATORS_AS_DELETED 0

// See explanation below for the following 4 definitions.
#define USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN 0
#define USE_RESULT_FROM_COROUTINE_OBJECT 0

#define USE_FINAL_AWAITER_AWAIT_SUSPEND_RETURNS_BOOL 0
#define USE_FINAL_AWAITER_AWAIT_SUSPEND_RETURNS_HANDLE 1

/**
Explanation
===========

Asymmetric transfer
Combinations: (impossible cases are marked X)            1   2   X   X   5   6   7   8
--------------------------------------------------------------------------------------
#define USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN            0   0   0   0   1   1   1   1
#define USE_RESULT_FROM_COROUTINE_OBJECT                 0   0   1   1   0   0   1   1
        USE_FINAL_AWAITER_AWAIT_SUSPEND_RETURNS_VOID     1   0   1   0   1   0   1   0   (implicit: 1 if the following two are 0)
#define USE_FINAL_AWAITER_AWAIT_SUSPEND_RETURNS_BOOL     0   1   0   1   0   1   0   1
#define USE_FINAL_AWAITER_AWAIT_SUSPEND_RETURNS_HANDLE   0   0   0   0   0   0   0   0

Symmetric transfer
Combinations: (impossible cases are marked X)            9   X   X   X  13   X  15   X
--------------------------------------------------------------------------------------
#define USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN            0   0   0   0   1   1   1   1
#define USE_RESULT_FROM_COROUTINE_OBJECT                 0   0   1   1   0   0   1   1
        USE_FINAL_AWAITER_AWAIT_SUSPEND_RETURNS_VOID     0   0   0   0   0   0   0   0   (implicit)
#define USE_FINAL_AWAITER_AWAIT_SUSPEND_RETURNS_BOOL     0   1   0   1   0   1   0   1
#define USE_FINAL_AWAITER_AWAIT_SUSPEND_RETURNS_HANDLE   1   1   1   1   1   1   1   1

X = impossible combination

FINAL_AWAITER_AWAIT_SUSPEND selection
-------------------------------------
USE_FINAL_AWAITER_AWAIT_SUSPEND_RETURNS_BOOL and USE_FINAL_AWAITER_AWAIT_SUSPEND_RETURNS_HANDLE
should not be 1 at the same time (USE_FINAL_AWAITER_AWAIT_SUSPEND_RETURNS_BOOL takes precedence).

To use symmetric transfer, set USE_FINAL_AWAITER_AWAIT_SUSPEND_RETURNS_HANDLE to 1 
and USE_FINAL_AWAITER_AWAIT_SUSPEND_RETURNS_BOOL to 0.

preprocessor directive				 				        final_awaiter::await_suspend has return type ...
------------------------------------------------------------------------------------------------------------
USE_FINAL_AWAITER_AWAIT_SUSPEND_RETURNS_BOOL    ( =1 )      bool
USE_FINAL_AWAITER_AWAIT_SUSPEND_RETURNS_HANDLE  ( =1 )      std::coroutine_handle<>
USE_FINAL_AWAITER_AWAIT_SUSPEND_RETURNS_VOID    (implicit)	void

USE_FINAL_AWAITER_AWAIT_SUSPEND_RETURNS_VOID is implicitly defined and corresponds to
USE_FINAL_AWAITER_AWAIT_SUSPEND_RETURNS_BOOL and USE_FINAL_AWAITER_AWAIT_SUSPEND_RETURNS_HANDLE both being 0.

USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN and USE_RESULT_FROM_COROUTINE_OBJECT
--------------------------------------------------------------------------
Usually, the result of a coroutine is stored in a variable in the promise_type object.

The result can be accessed from the coroutine return type (async_task or async_ltask in the case of corolib)
using the std::coroutine_handle<promise_type> membee variable to the promise_type object.

In corolib, it is also possible to store the result in the async_task or async_ltask object.
To make this possible, the promise_type object must have a "backward link" to the async_task or async_ltask object.
This link is normally not present: some extra code had to be added.
To enable this code, set USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN to 1.

To save the result in the async_task or async_ltask object, also set USE_RESULT_FROM_COROUTINE_OBJECT to 1.

USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN = 1 also enables the use of two extra tracking variables.
In other words, USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN = 1 can be used to enable extra tracking,
without storing the result in the async_task or async_ltask object.

With USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN = 0, the values in the tracker columns c>p and c<p
(displayed in the table when leaving an application) are always 0.
To avoid this, make sure that variable USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN in ../../lib/tracker.cpp
uses the same value as USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN in this file.

USE_RESULT_FROM_COROUTINE_OBJECT = 1 requires USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN = 1.

However, for optimal performance, set USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN to 0.
Consequently, USE_RESULT_FROM_COROUTINE_OBJECT must also be 0.

The reader is also referred to ../../final_suspend/Avoiding_memory_leaks.md,
section "Pushing the result from the promise_type object to the async_task object," for further information.

Conclusion
----------
Use combinations 9, 13 or 15 only, with 9 being the preferred solution.

*/

#define USE_AWAITER_AWAIT_SUSPEND_RETURNS_BOOL 0
#define USE_AWAITER_AWAIT_SUSPEND_RETURNS_HANDLE 0

/*

AWAITER_AWAIT_SUSPEND selection
-------------------------------
USE_AWAITER_AWAIT_SUSPEND_RETURNS_BOOL and USE_AWAITER_AWAIT_SUSPEND_RETURNS_HANDLE
should not be 1 at the same time (USE_AWAITER_AWAIT_SUSPEND_RETURNS_BOOL takes precedence).

preprocessor directive				 		            awaiter::await_suspend has return type ...
--------------------------------------------------------------------------------------------------
USE_AWAITER_AWAIT_SUSPEND_RETURNS_BOOL      ( =1 )      bool
USE_AWAITER_AWAIT_SUSPEND_RETURNS_HANDLE	( =1 )      std::coroutine_handle<>
USE_AWAITER_AWAIT_SUSPEND_RETURNS_VOID 		(implicit)  void

USE_AWAITER_AWAIT_SUSPEND_RETURNS_VOID is implicitly defined and corresponds to
USE_AWAITER_AWAIT_SUSPEND_RETURNS_BOOL and USE_AWAITER_AWAIT_SUSPEND_RETURNS_HANDLE both being 0.

*/

/**
Overview of possible and used combinations for await_ready, await_suspend and await_resume
==========================================================================================

type                            return type                 usage in corolib
        await_* function                                    numbers: see tables above 
------------------------------------------------------------------------------------------------
async_task | async_ltask
    awaiter
        await_ready             bool                        return value is calculated
        await_suspend           void                        async_task: (no resumption from here)
                                                            async_ltask: m_async_ltask.m_coro_handle.resume();
                                bool                        async_task: (no resumption from here)
															async_ltask: m_async_ltask.m_coro_handle.resume();
                                std::coroutine_handle<>     async_task: return std::noop_coroutine;
															async_ltask: return m_async_ltask.m_coro_handle;
        await_resume            TYPE or void				

    promise_type
        initial_awaiter                                     std::suspend_never (async_task)
                                                            std::suspend_always (async_ltask)
            await_ready         bool                        true: async_task
                                                            false: async_ltask
            await_suspend       void
                                bool                        this variant is not used
                                std::coroutine_handle<>     this variant is not used
            await_resume        void

        final_awaiter
            await_ready         bool                        always returns false
            await_suspend       void                        1, 5, 7 
                                bool                        2, 6, 8
                                std::coroutine_handle<>     9, 12, 15
            await_resume        void
*/

#if USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN
#include <assert.h>
#endif

#define USE_RVALUE_REFERENCE_RETURN_TYPE 1

#include "result.h"

namespace corolib
{
    // ---------------------------------------------------------------------
    // final_awaiter
    // ---------------------------------------------------------------------

    template<typename handle_type_own>
    struct final_awaiter : public final_awaiter_tracker
    {
        bool await_ready() noexcept
        {
            clprint(PRI2, "%p: final_awaiter::await_ready()\n", this);
            return false;
        }
		
#if USE_FINAL_AWAITER_AWAIT_SUSPEND_RETURNS_BOOL
        bool await_suspend(handle_type_own h) noexcept
        {
            clprint(PRI2, "%p: final_awaiter_bool::await_suspend()\n"
                "\th.promise().m_continuation = %p\n"
                "\t(will resume if != nullptr)\n",
                this, h.promise().m_continuation);
            if (h.promise().m_continuation)
                h.promise().m_continuation.resume();
            return true;
        }
#elif USE_FINAL_AWAITER_AWAIT_SUSPEND_RETURNS_HANDLE
        std::coroutine_handle<> await_suspend(handle_type_own h) noexcept
        {
            clprint(PRI2, "%p: final_awaiter::await_suspend()\n"
                "\th.promise().m_continuation = %p\n"
                "\t(will resume if != nullptr)\n",
                this, h.promise().m_continuation);
            if (h.promise().m_continuation)
                return h.promise().m_continuation;
            else
                return std::noop_coroutine();
        }
#else
        void await_suspend(handle_type_own h) noexcept
        {
            clprint(PRI2, "%p: final_awaiter::await_suspend()\n"
                "\th.promise().m_continuation = %p\n"
                "\t(will resume if != nullptr)\n",
                this, h.promise().m_continuation);
            if (h.promise().m_continuation)
                h.promise().m_continuation.resume();
        } 
#endif
        void await_resume() noexcept
        {
            clprint(PRI2, "%p: final_awaiter::await_resume()\n", this);
        }
    };

    // ---------------------------------------------------------------------
    // template<typename TYPE> struct promise_task_type
    // ---------------------------------------------------------------------

    template<typename TYPE>
    class async_task_base;

    template<typename TYPE>
    struct promise_task_type : private promise_type_tracker
    {
        promise_task_type()
            : m_continuation(nullptr)
            , m_ctr(nullptr)
            , m_waitany(nullptr)
#if !USE_RESULT_FROM_COROUTINE_OBJECT
            , m_result{ }
#endif
        {
            clprint(PRI2, "%p: promise_task_type<TYPE>::promise_task_type()\n", this);
        }

        ~promise_task_type()
        {
            clprint(PRI2, "%p: promise_task_type<TYPE>::~promise_task_type()\n", this);
#if USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN
            promise_destructor_admin();
#endif
        }

        /**
         * @brief inform_interested_parties is an auxiliary function that
         * informs the coroutine that references this async_task object using a when_all or a when_any
         * or a function that awaits the completion of this async_task in a different thread
         * that the async_task has completed.
         * The function is called from return_value.
         */
        void inform_interested_parties()
        {
            clprint(PRI2, "%p: promise_task_type<TYPE>::inform_interested_parties():\n"
                "\tm_ctr = %p, m_waitany = %p, m_continuation = %p\n",
                this, m_ctr, m_waitany, m_continuation);
            if (m_ctr)
            {
                clprint(PRI2, "%p: promise_task_type<TYPE>::inform_interested_parties(): before m_ctr->completed();\n", this);
                m_continuation = m_ctr->completed();
                clprint(PRI2, "%p: promise_task_type<TYPE>::inform_interested_parties(): after m_ctr->completed();\n", this);
            }
            else if (m_waitany)
            {
                clprint(PRI2, "%p: promise_task_type<TYPE>::inform_interested_parties(): before m_waitany->completed();\n", this);
                m_continuation = m_waitany->completed();
                clprint(PRI2, "%p: promise_task_type<TYPE>::inform_interested_parties(): after m_waitany->completed();\n", this);
            }
#if !USE_RESULT_FROM_COROUTINE_OBJECT
            else if (m_result.wait_for_semaphore_release())
            {
                clprint(PRI2, "%p: promise_task_type<TYPE>::inform_interested_parties(): before m_sema.signal();\n", this);
                m_sema.signal();
                clprint(PRI2, "%p: promise_task_type<TYPE>::inform_interested_parties(): after m_sema.signal();\n", this);
            }
#else
            else if (m_coroutine_object->m_result.wait_for_semaphore_release())
            {
                clprint(PRI2, "%p: promise_task_type<TYPE>::inform_interested_parties(): before m_sema.signal();\n", this);
                m_sema.signal();
                clprint(PRI2, "%p: promise_task_type<TYPE>::inform_interested_parties(): after m_sema.signal();\n", this);
            }
#endif
        }

        void return_value(const TYPE& v)
        {
            clprint(PRI2, "%p: promise_task_type<TYPE>::return_value(const TYPE& v): begin\n", this);
#if !USE_RESULT_FROM_COROUTINE_OBJECT
            m_result.set_value(v);
#else
            clprint(PRI2, "%p: promise_task_type<TYPE>::return_value(const TYPE& v): m_coroutine_object = %p (m_coroutine_valid = %d)\n",
                this, m_coroutine_object, m_coroutine_valid);
            if (m_coroutine_valid)
            {
                m_coroutine_object->m_result.set_value(v);
            }
#endif
            inform_interested_parties();
            clprint(PRI2, "%p: promise_task_type<TYPE>::return_value(const TYPE& v): end\n", this);
        }

        void return_value(TYPE&& v)
        {
            clprint(PRI2, "%p: promise_task_type<TYPE>::return_value(TYPE&& v): begin\n", this);
#if !USE_RESULT_FROM_COROUTINE_OBJECT
            m_result.set_value(std::forward<TYPE>(v));
#else
            clprint(PRI2, "%p: promise_task_type<TYPE>::return_value(TYPE&& v): m_coroutine_object = %p (m_coroutine_valid = %d)\n",
                this, m_coroutine_object, m_coroutine_valid);
            if (m_coroutine_valid)
            {
                m_coroutine_object->m_result.set_value(std::forward<TYPE>(v));
            }
#endif
            inform_interested_parties();
            clprint(PRI2, "%p: promise_task_type<TYPE>::return_value(TYPE&& v): end\n", this);
        }

        void unhandled_exception()
        {
            clprint(PRI1, "%p: promise_task_type<TYPE>::unhandled_exception()\n", this);
#if !USE_RESULT_FROM_COROUTINE_OBJECT
            m_result.set_exception(std::current_exception());
#else
            if (m_coroutine_valid)
            {
                m_coroutine_object->m_result.set_exception(std::current_exception());
            }
#endif
            inform_interested_parties();
        }

#if !USE_RESULT_FROM_COROUTINE_OBJECT
        TYPE get_result_promise()
        {
            return m_result.retrieve_result();
        }

        TYPE&& get_result_promise_move()
        {
            return m_result.retrieve_result_move();
        }
#endif

#if USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN
        void link_coroutine_object(async_task_base<TYPE>* coroutine_object)
        {
            m_coroutine_object = coroutine_object;
            m_coroutine_valid = true;
            m_coroutine_object->link_promise_type(this);
        }

        void unlink_coroutine_object()
        {
            m_coroutine_valid = false;
        }

        void promise_destructor_admin()
        {
            clprint(PRI2, "%p: promise_task_type<TYPE>::promise_destructor_admin():\n"
                "\tm_coroutine_object = %p (m_coroutine_valid = %d)\n",
                this, m_coroutine_object, m_coroutine_valid);
            if (m_coroutine_valid)
            {
                m_coroutine_object->unlink_promise_type();
                ++tracker_obj.nr_dying_promises_detecting_live_coroutine;
            }
            else
            {
                ++tracker_obj.nr_dying_promises_detecting_dead_coroutine;
            }
        }
#endif

    public:
        std::coroutine_handle<> m_continuation;
        when_all_counter* m_ctr;
        when_any_one* m_waitany;
        Semaphore m_sema;
#if !USE_RESULT_FROM_COROUTINE_OBJECT
        result_t<TYPE> m_result;
#endif
#if USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN
        async_task_base<TYPE>* m_coroutine_object = nullptr;
        bool m_coroutine_valid = false;
#endif      
    }; // struct promise_task_type

    // ---------------------------------------------------------------------
    // template<typename TYPE> class async_task_base
    // ---------------------------------------------------------------------

    /** 
     * @brief class async_task_base
     */
#if USE_ASYNC_BASE
    template<typename TYPE>
    class async_task_base : public async_base, private coroutine_tracker
#else
    template<typename TYPE>
    class async_task_base : private coroutine_tracker
#endif
    {
    public:
        friend struct promise_task_type<TYPE>;

        using promise_type = promise_task_type<TYPE>;
        using handle_type = std::coroutine_handle<promise_type>;

        /**
         * @brief this constructor is called from promise_type::get_return_object()
         */
        async_task_base(handle_type h)
            : m_coro_handle{ h }
#if USE_RESULT_FROM_COROUTINE_OBJECT
            , m_result{ }
#endif
        {
            clprint(PRI2, "%p: async_task_base<TYPE>::async_task_base(handle_type h): promise = %p\n", this, &m_coro_handle.promise());
#if USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN
            m_coro_handle.promise().link_coroutine_object(this);
#endif
        }

        /**
         * @brief this constructor can be used to construct a "placeholder" async_task object
         * to which a "real" async_task object (constructed by the previous constuctor)
         * will be assigned.
         */
        async_task_base()
            : m_coro_handle{ nullptr }
#if USE_RESULT_FROM_COROUTINE_OBJECT
            , m_result{ }
#endif
        {
        }

        async_task_base(const async_task_base&) = delete;
#if DECLARE_MOVE_CONSTRUCTORS_AS_DELETED
        async_task_base(async_task_base&&) = delete;
#else
        async_task_base(async_task_base&& other) noexcept
            : m_coro_handle{ other.m_coro_handle}
#if USE_RESULT_FROM_COROUTINE_OBJECT
            , m_result{ std::move(other.m_result) }
#endif
        {
            clprint(PRI2, "%p: async_task_base<TYPE>::async_task_base(async_task_base&& other) noexcept\n", this);
            other.m_coro_handle = nullptr;
#if USE_RESULT_FROM_COROUTINE_OBJECT
            other.m_result = { };
#endif
#if USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN
            m_promise_type = other.m_promise_type;
            m_promise_valid = other.m_promise_valid;
            other.m_promise_type = nullptr;
            other.m_promise_valid = false;
#endif
        }
#endif

        void destroy_coroutine_frame()
        {
            if (m_coro_handle)  // Does the coroutine_handle still contain a valid pointer to the coroutine frame/state?
            {
                if (m_coro_handle.done()) {     // Has the coroutine reached the final suspend point (and cleared the "resume" function pointer)?
                    // Yes
                    ++tracker_obj.nr_dying_coroutines_handle_done;
                    m_coro_handle.destroy();    // Call "destroy" function
                }
                else {
                    clprint(PRI1, "%p: async_task_base<TYPE>::destroy_coroutine_frame(): m_coro_handle.done() returned false\n", this);
                    ++tracker_obj.nr_dying_coroutines_handle_not_done;
                }
            }
        }

        ~async_task_base()
        {
            clprint(PRI2, "%p: async_task_base<TYPE>::~async_task_base()\n", this);
#if USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN
            coroutine_destructor_admin();
#endif
            destroy_coroutine_frame();
        }

        async_task_base& operator = (const async_task_base&) = delete;
#if DECLARE_MOVE_ASSIGMENT_OPERATORS_AS_DELETED
        async_task_base& operator = (async_task_base&&) = delete;
#else
        async_task_base& operator = (async_task_base&& other)
        {
            clprint(PRI2, "%p: async_task_base<TYPE>::async_task_base = (async_task_base&& other)\n", this);
            destroy_coroutine_frame();
            m_coro_handle = other.m_coro_handle;
#if USE_RESULT_FROM_COROUTINE_OBJECT
            m_result = std::move(other.m_result);
#endif
            other.m_coro_handle = nullptr;
#if USE_RESULT_FROM_COROUTINE_OBJECT
            other.m_result = { };
#endif
#if USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN
            m_promise_type = other.m_promise_type;
            m_promise_valid = other.m_promise_valid;
            other.m_promise_type = nullptr;
            other.m_promise_valid = false;
#endif
            return *this;
        }
#endif
        /**
         * @brief Starts a lazy coroutine.
         * Should be a member function of async_ltask, but g++ does not find m_coro_handle.
         */
        void baseStart()
        {
            clprint(PRI2, "async_task_base<TYPE>::baseStart(): before m_coro_handle.resume();\n");
            m_coro_handle.resume();
            clprint(PRI2, "async_task_base<TYPE>::baseStart(): after m_coro_handle.resume();\n");
        }

        /**
         * @brief wait is the counterpart of get_result for an asynchronous task
         * that returns void instead of any other type.
         * See get_result for more information on its use.
         * @brief waitIfNotReady instructs wait to wait by default
         * if the promise is not ready.
         */
        void wait(bool waitIfNotReady = true)
        {
            clprint(PRI2, "%p: async_task_base<TYPE>::wait(%d)\n", this, waitIfNotReady);

            if (waitIfNotReady) {
#if !USE_RESULT_FROM_COROUTINE_OBJECT
                clprint(PRI2, "%p: async_task_base<TYPE>::wait(): m_coro_handle.promise().m_result.wait_for_result()\n", this);
                if (m_coro_handle.promise().m_result.wait_for_result())
#else
                clprint(PRI2, "%p: async_task_base<TYPE>::wait(): m_result.wait_for_result()\n", this);
                if (m_result.wait_for_result())
#endif
                {
                    clprint(PRI2, "%p: async_task_base<TYPE>::wait(): m_coro_handle.promise().m_sema.wait()\n", this);
                    m_coro_handle.promise().m_sema.wait();
                }
            }
#if !USE_RESULT_FROM_COROUTINE_OBJECT
            m_coro_handle.promise().m_result.retrieve_result();
#else
            m_result.retrieve_result();
#endif
        }

        /**
         * @brief get_result retrieves the result of the embedded promise.
         * If the coroutine returning the async_task_base object has not yet returned,
         * get_result will wait for the semaphone to be signaled,
         * which can only be done from another thread
         * (the wait() call on the semaphore will block the current thread).
         * Therefore:
         * Use co_await first to make sure that the coroutine has returned.
         * If this is not possible (because you cannot use co_await in a normal function),
         * make sure there is another thread that will
         * resume the coroutine and make it return.
         * @brief waitIfNotReady instructs get_result to wait by default
         * if the promise is not ready.
         * @return
         */
#if USE_RVALUE_REFERENCE_RETURN_TYPE
        decltype(auto) get_result(bool waitIfNotReady = true)
        {
            clprint(PRI2, "%p: async_task_base<TYPE>::get_result(%d)\n", this, waitIfNotReady);
#if USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN
            get_result_admin();
#endif

            if (waitIfNotReady) {
#if !USE_RESULT_FROM_COROUTINE_OBJECT
                clprint(PRI2, "%p: async_task_base<TYPE>::get_result(): m_coro_handle.promise().m_result.wait_for_result()\n", this);
                if (m_coro_handle.promise().m_result.wait_for_result())
#else
                clprint(PRI2, "%p: async_task_base<TYPE>::get_result(): m_result.wait_for_result()\n", this);
                if (m_result.wait_for_result())
#endif
                {
                    clprint(PRI2, "%p: async_task_base<TYPE>::get_result(): m_coro_handle.promise().m_sema.wait()\n", this);
                    m_coro_handle.promise().m_sema.wait();
                }
            }

#if !USE_RESULT_FROM_COROUTINE_OBJECT
            clprint(PRI2, "%p: async_task_base<TYPE>::get_result(): return m_coro_handle.promise().m_result.retrieve_result();\n", this);
            return m_coro_handle.promise().m_result.retrieve_result_move();
#else
            clprint(PRI2, "%p: async_task_base<TYPE>::get_result(): return m_result.retrieve_result();\n", this);
            return m_result.retrieve_result_move();
#endif
        }
#else
        TYPE get_result(bool waitIfNotReady = true)
        {
            clprint(PRI2, "%p: async_task_base<TYPE>::get_result(%d)\n", this, waitIfNotReady);
#if USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN
            get_result_admin();
#endif

            if (waitIfNotReady) {
#if !USE_RESULT_FROM_COROUTINE_OBJECT
                clprint(PRI2, "%p: async_task_base<TYPE>::get_result(): m_coro_handle.promise().m_result.wait_for_result()\n", this);
                if (m_coro_handle.promise().m_result.wait_for_result())
#else
                clprint(PRI2, "%p: async_task_base<TYPE>::get_result(): m_result.wait_for_result()\n", this);
                if (m_result.wait_for_result())
#endif
                {
                    clprint(PRI2, "%p: async_task_base<TYPE>::get_result(): m_coro_handle.promise().m_sema.wait()\n", this);
                    m_coro_handle.promise().m_sema.wait();
                }
            }

#if !USE_RESULT_FROM_COROUTINE_OBJECT
            clprint(PRI2, "%p: async_task_base<TYPE>::get_result(): return m_coro_handle.promise().m_result.retrieve_result();\n", this);
            return m_coro_handle.promise().m_result.retrieve_result();
#else
            clprint(PRI2, "%p: async_task_base<TYPE>::get_result(): return m_result.retrieve_result();\n", this);
            return m_result.retrieve_result();
#endif
        }
#endif

        bool is_ready() override_if_async_base
        {
            bool ready = false;
#if USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN
            ready_admin();
#endif
#if !USE_RESULT_FROM_COROUTINE_OBJECT
            if (m_coro_handle)
                ready = m_coro_handle.promise().m_result.is_ready();
#else
            clprint(PRI2, "%p: void async_task_base<TYPE>::is_ready() returns %d\n", this, m_result.is_ready());
            ready = m_result.is_ready();
#endif
            clprint(PRI2, "%p: async_task_base<TYPE>::is_ready() returns %d\n", this, ready);
            return ready;
        }

#if USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN
        void ready_admin()
        {
            if (!m_promise_valid)
            {
                clprint(PRI1, "%p: async_task_base<TYPE>::ready_admin(): retrieving value from destructed promise %p!!!\n",
                    this, m_promise_type);
                ++tracker_obj.nr_access_errors;
            }
        }
#endif

        /**
         * @brief called from the constructors and destructor of when_all
         *
         */
        void setCounter(when_all_counter* ctr) override_if_async_base
        {
            clprint(PRI2, "%p: void m_async_task_base<TYPE>::setCounter(%p)\n", this, ctr);
            m_coro_handle.promise().m_ctr = ctr;
        }

        /**
         * @brief called from the constructors and destructor of when_any
         *
         */
        void setWaitAny(when_any_one* waitany) override_if_async_base
        {
            clprint(PRI2, "%p: void m_async_task_base<TYPE>::setWaitAny(%p)\n", this, waitany);
            m_coro_handle.promise().m_waitany = waitany;
        }

        void reset()
        {
#if !USE_RESULT_FROM_COROUTINE_OBJECT
            if (m_coro_handle)
                m_coro_handle.promise().m_result.reset();
#else
            m_result.reset();
#endif
        }

#if USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN
        void link_promise_type(promise_type* pt)
        {
            m_promise_type = pt;
            m_promise_valid = true;
        }

        void unlink_promise_type()
        {
            m_promise_valid = false;
        }

        void coroutine_destructor_admin()
        {
            clprint(PRI2, "%p: async_task_base<TYPE>::coroutine_destructor_admin(): promise = %p (valid = %d)\n", 
                        this, m_promise_type, m_promise_valid);
            if (m_promise_valid)
            {
                m_promise_type->unlink_coroutine_object();
                ++tracker_obj.nr_dying_coroutines_detecting_live_promise;
                assert(&m_coro_handle.promise() == m_promise_type);
            }
            else
            {
                ++tracker_obj.nr_dying_coroutines_detecting_dead_promise;
            }
        }

        void get_result_admin()
        {
#if !USE_RESULT_FROM_COROUTINE_OBJECT
            if (!m_promise_valid)
            {
                clprint(PRI1, "%p: async_task_base<TYPE>::get_result_admin(): promise %p invalid!!!\n", 
                            this, m_promise_type);
                ++tracker_obj.nr_access_errors;
            }
#else
            if (!m_promise_valid)
            {
                clprint(PRI1, "%p: async_task_base<TYPE>::get_result_admin(): promise %p invalid!!!\n", 
                            this, m_promise_type);
            }
#endif
        }
#endif

    protected:
        handle_type m_coro_handle;
#if USE_RESULT_FROM_COROUTINE_OBJECT
        result_t<TYPE> m_result;
#endif
#if USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN
        promise_type* m_promise_type = nullptr;
        bool m_promise_valid = false;
#endif
    }; // template<typename TYPE> class async_task_base

    // ---------------------------------------------------------------------
    // template<typename TYPE> class async_task
    // ---------------------------------------------------------------------

    /**
     * @brief class async_task
     */
    template<typename TYPE>
    class async_task : public async_task_base<TYPE>
    {
    public:
        using handle_type = typename async_task_base<TYPE>::handle_type;

        struct promise_type;
        using handle_type_own = std::coroutine_handle<promise_type>;
 
        /** 
         * @brief this constructor is called from promise_type::get_return_object()
         */
        async_task(handle_type h)
            : async_task_base<TYPE>(h)
        {
            clprint(PRI2, "%p: async_task<TYPE>::async_task(handle_type h)\n", this);
        }

        /**
         * @brief this constructor can be used to construct a "placeholder" async_task object
         * to which a "real" async_task object (constructed by the previous constuctor)
         * will be assigned.
         */
        async_task() = default;

        /**
         * @brief start is a dummy function for eager start coroutines, but it required because
         * of its call in when_all and when_any.
         */
        void start() override_if_async_base
        {
        }

        auto operator co_await() noexcept
        {
            class awaiter
            {
            public:
                awaiter(async_task& async_task_)
                    : m_async_task(async_task_)
                {
                }

                bool await_ready()
                {
#if !USE_RESULT_FROM_COROUTINE_OBJECT
                    const bool ready = m_async_task.m_coro_handle.promise().m_result.is_ready();
#else
                    const bool ready = m_async_task.m_result.is_ready();
#endif
                    clprint(PRI2, "%p: async_task<TYPE>::await_ready(): return %d;\n", this, ready);
                    return ready;
                }

#if USE_AWAITER_AWAIT_SUSPEND_RETURNS_BOOL
                bool await_suspend(std::coroutine_handle<> h)
                {
                    clprint(PRI2, "%p: async_task<TYPE>::await_suspend(std::coroutine_handle<> h)\n", this);
                    m_async_task.m_coro_handle.promise().m_continuation = h;
                    return true;
                }
#elif USE_AWAITER_AWAIT_SUSPEND_RETURNS_HANDLE
                std::coroutine_handle<> await_suspend(std::coroutine_handle<> h)
                {
                    clprint(PRI2, "%p: async_task<TYPE>::await_suspend(std::coroutine_handle<> h)\n", this);
                    m_async_task.m_coro_handle.promise().m_continuation = h;
                    return std::noop_coroutine();
                }
#else
                void await_suspend(std::coroutine_handle<> h)
                {
                    clprint(PRI2, "%p: async_task<TYPE>::await_suspend(std::coroutine_handle<> h)\n", this);
                    m_async_task.m_coro_handle.promise().m_continuation = h;
                }
#endif

#if USE_RVALUE_REFERENCE_RETURN_TYPE
                TYPE&& await_resume()
                {
                    clprint(PRI2, "%p: async_task<TYPE>::await_resume()\n", this);
#if !USE_RESULT_FROM_COROUTINE_OBJECT
                    return m_async_task.m_coro_handle.promise().get_result_promise_move();
#else
                    return m_async_task.m_result.retrieve_result_move();
#endif
                }
#else
                TYPE await_resume()
                {
                    clprint(PRI2, "%p: async_task<TYPE>::await_resume()\n", this);
#if !USE_RESULT_FROM_COROUTINE_OBJECT
                    return m_async_task.m_coro_handle.promise().get_result_promise();
#else
                    return m_async_task.m_result.retrieve_result();
#endif
                }
#endif

            private:
                async_task& m_async_task;
            };

            return awaiter{ *this };
        }

        struct promise_type : public promise_task_type<TYPE>
        {
            friend class async_task;
            
            auto get_return_object()
            {
                clprint(PRI2, "%p: async_task<TYPE>::promise_type::get_return_object()\n", this);
                return async_task<TYPE>{handle_type::from_promise(*this)};
            }

            auto initial_suspend()
            {
                clprint(PRI2, "%p: async_task<TYPE>::promise_type::initial_suspend()\n", this);
                return std::suspend_never{};
            }

			auto final_suspend() noexcept
            {
                clprint(PRI2, "%p: async_task<TYPE>::promise_type::final_suspend()\n", this);
                return final_awaiter<handle_type_own>{};
            }

        }; // struct promise_type

    }; // template<typename TYPE> class async_task

    // ---------------------------------------------------------------------
    // template<typename TYPE> class async_ltask
    // ---------------------------------------------------------------------

    /** 
     * @class async_ltask
     */
    template<typename TYPE>
    class async_ltask : public async_task_base<TYPE>
    {
    public:
        using handle_type = typename async_task_base<TYPE>::handle_type;

        struct promise_type;
        using handle_type_own = std::coroutine_handle<promise_type>;

        /**
         * @brief this constructor is called from promise_type::get_return_object()
         */
        async_ltask(handle_type h)
            : async_task_base<TYPE>(h)
        {
            clprint(PRI2, "%p: async_ltask<TYPE>::async_task(handle_type h)\n", this);
        }

        /**
         * @brief this constructor can be used to construct a "placeholder" async_task object
         * to which a "real" async_task object (constructed by the previous constuctor)
         * will be assigned.
         */
        async_ltask() = default;

        /**
         * @brief start starts a lazy coroutine.
         * 
         */
        void start() override_if_async_base
        {
            this->baseStart();
        }

        auto operator co_await() noexcept
        {
            class awaiter
            {
            public:
                awaiter(async_ltask& async_ltask_)
                    : m_async_ltask(async_ltask_)
                {
                }

                bool await_ready()
                {
#if !USE_RESULT_FROM_COROUTINE_OBJECT
                    const bool ready = m_async_ltask.m_coro_handle.promise().m_result.is_ready();
#else
                    const bool ready = m_async_ltask.m_result.is_ready();
#endif
                    clprint(PRI2, "%p: async_ltask<TYPE>::await_ready(): return %d;\n", this, ready);
                    return ready;
                }

#if USE_AWAITER_AWAIT_SUSPEND_RETURNS_BOOL
                bool await_suspend(std::coroutine_handle<> h)
                {
                    clprint(PRI2, "%p: async_ltask<TYPE>::await_suspend(std::coroutine_handle<> h = %p)\n", this, h);
                    m_async_ltask.m_coro_handle.promise().m_continuation = h;
                    clprint(PRI2, "%p: async_ltask<TYPE>::await_suspend(std::coroutine_handle<> h)\n"
                        "\tm_async_ltask.m_coro_handle.resume(); \n", this);
                    m_async_ltask.m_coro_handle.resume();
                    return true;
                }
#elif USE_AWAITER_AWAIT_SUSPEND_RETURNS_HANDLE
                std::coroutine_handle<> await_suspend(std::coroutine_handle<> h)
                {
                    clprint(PRI2, "%p: async_ltask<TYPE>::await_suspend(std::coroutine_handle<> h = %p)\n", this, h);
                    m_async_ltask.m_coro_handle.promise().m_continuation = h;
                    clprint(PRI2, "%p: async_ltask<TYPE>::await_suspend(std::coroutine_handle<> h)\n"
                        "\tm_async_ltask.m_coro_handle.resume(); \n", this);
                    return m_async_ltask.m_coro_handle;
                }
#else
                void await_suspend(std::coroutine_handle<> h)
                {
                    clprint(PRI2, "%p: async_ltask<TYPE>::await_suspend(std::coroutine_handle<> h = %p)\n", this, h);
                    m_async_ltask.m_coro_handle.promise().m_continuation = h;
                    clprint(PRI2, "%p: async_ltask<TYPE>::await_suspend(std::coroutine_handle<> h)\n"
                                  "\tm_async_ltask.m_coro_handle.resume(); \n", this);
                    m_async_ltask.m_coro_handle.resume();
                }
#endif

#if USE_RVALUE_REFERENCE_RETURN_TYPE
                TYPE&& await_resume()
                {
                    clprint(PRI2, "%p: m_async_ltask<TYPE>::await_resume()\n", this);
#if !USE_RESULT_FROM_COROUTINE_OBJECT
                    return m_async_ltask.m_coro_handle.promise().get_result_promise_move();
#else
                    return m_async_ltask.m_result.retrieve_result_move();
#endif
                }
#else
                TYPE await_resume()
                {
                    clprint(PRI2, "%p: m_async_ltask<TYPE>::await_resume()\n", this);
#if !USE_RESULT_FROM_COROUTINE_OBJECT
                    return m_async_ltask.m_coro_handle.promise().get_result_promise();
#else
                    return m_async_ltask.m_result.retrieve_result();
#endif
                }
#endif

            private:
                async_ltask& m_async_ltask;
            };

            return awaiter{ *this };
        }

        struct promise_type : public promise_task_type<TYPE>
        {
            friend class async_ltask;
 
            auto get_return_object()
            {
                clprint(PRI2, "%p: async_ltask<TYPE>::promise_type::get_return_object()\n", this);
                return async_ltask<TYPE>{handle_type::from_promise(*this)};
            }

            auto initial_suspend()
            {
                clprint(PRI2, "%p: async_ltask<TYPE>::promise_type::initial_suspend()\n", this);
                return std::suspend_always{};
            }

			auto final_suspend() noexcept
            {
                clprint(PRI2, "%p: async_task<TYPE>::promise_type::final_suspend()\n", this);
                return final_awaiter<handle_type_own>{};
            }

        }; // struct promise_type

    }; // template<typename TYPE> class async_ltask

    // ---------------------------------------------------------------------
    // template<> struct promise_task_type<void>
    // ---------------------------------------------------------------------

    template<>
    struct promise_task_type<void> : private promise_type_tracker
    {
        promise_task_type()
            : m_continuation(nullptr)
            , m_ctr(nullptr)
            , m_waitany(nullptr)
#if !USE_RESULT_FROM_COROUTINE_OBJECT
            , m_result{ }
#endif
        {
            clprint(PRI2, "%p: promise_task_type<void>::promise_task_type()\n", this);
        }

        ~promise_task_type()
        {
            clprint(PRI2, "%p: promise_task_type<void>::~promise_task_type()\n", this);
#if USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN
            promise_destructor_admin();
#endif
        }

        /**
         * @brief inform_interested_parties is an auxiliary function that
         * informs the coroutine that references this async_task object using a when_all or a when_any
         * or a function that awaits the completion of this async_task in a different thread
         * that the async_task has completed.
         * The function is called from return_void.
         */
        void inform_interested_parties()
        {
            clprint(PRI2, "%p: promise_task_type<void>::inform_interested_parties():\n"
                "\tm_ctr = %p, m_waitany = %p, m_continuation = %p\n",
                this, m_ctr, m_waitany, m_continuation);
            if (m_ctr)
            {
                clprint(PRI2, "%p: promise_task_type<void>::inform_interested_parties(): before m_ctr->completed();\n", this);
                m_continuation = m_ctr->completed();
                clprint(PRI2, "%p: promise_task_type<void>::inform_interested_parties(): after m_ctr->completed();\n", this);
            }
            else if (m_waitany)
            {
                clprint(PRI2, "%p: promise_task_type<void>::inform_interested_parties(): before m_waitany->completed();\n", this);
                m_continuation = m_waitany->completed();
                clprint(PRI2, "%p: promise_task_type<void>::inform_interested_parties(): after m_waitany->completed();\n", this);
            }
#if !USE_RESULT_FROM_COROUTINE_OBJECT
            else if (m_result.wait_for_semaphore_release())
            {
                clprint(PRI2, "%p: promise_task_type<void>::inform_interested_parties(): before m_sema.signal();\n", this);
                m_sema.signal();
                clprint(PRI2, "%p: promise_task_type<void>::inform_interested_parties(): after m_sema.signal();\n", this);
            }
#else
            else if (m_coroutine_object->m_result.wait_for_semaphore_release())
            {
                clprint(PRI2, "%p: promise_task_type<void>::inform_interested_parties(): before m_sema.signal();\n", this);
                m_sema.signal();
                clprint(PRI2, "%p: promise_task_type<void>::inform_interested_parties(): after m_sema.signal();\n", this);
            }
#endif
        }

        void return_void()
        {
            clprint(PRI2, "%p: promise_task_type<void>::return_void(): begin\n", this);
#if USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN
            clprint(PRI2, "%p: promise_task_type<void>::return_void(): m_coroutine_object = %p (m_coroutine_valid = %d)\n",
                this, m_coroutine_object, m_coroutine_valid);
#endif
#if !USE_RESULT_FROM_COROUTINE_OBJECT
            m_result.set_value();
#else
            if (m_coroutine_valid)
                m_coroutine_object->m_result.set_value();
#endif
            inform_interested_parties();
            clprint(PRI2, "%p: promise_task_type<void>::return_void(): end\n", this);
        }

        void unhandled_exception()
        {
            clprint(PRI1, "%p: promise_task_type<void>::unhandled_exception()\n", this);
#if !USE_RESULT_FROM_COROUTINE_OBJECT
            m_result.set_exception(std::current_exception());
#else
            if (m_coroutine_valid)
            {
                m_coroutine_object->m_result.set_exception(std::current_exception());
            }
#endif
            inform_interested_parties();
        }

#if !USE_RESULT_FROM_COROUTINE_OBJECT
        void get_result_promise()
        {
            clprint(PRI2, "%p: apromise_base_type<void>::get_result_promise()\n", this);
            m_result.retrieve_result();
        }
#endif

#if USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN
        void link_coroutine_object(async_task_base<void>* coroutine_object)
        {
            m_coroutine_object = coroutine_object;
            m_coroutine_valid = true;
            m_coroutine_object->link_promise_type(this);
        }

        void unlink_coroutine_object()
        {
            m_coroutine_valid = false;
        }

        void promise_destructor_admin()
        {
            clprint(PRI2, "%p: promise_task_type<void>::promise_destructor_admin():\n"
                "\tm_coroutine_object = %p (m_coroutine_valid = %d)\n",
                this, m_coroutine_object, m_coroutine_valid);
            if (m_coroutine_valid)
            {
                m_coroutine_object->unlink_promise_type();
                ++tracker_obj.nr_dying_promises_detecting_live_coroutine;
            }
            else
            {
                ++tracker_obj.nr_dying_promises_detecting_dead_coroutine;
            }
        }
#endif

    public:
        std::coroutine_handle<> m_continuation;
        when_all_counter* m_ctr;
        when_any_one* m_waitany;
        Semaphore m_sema;
#if !USE_RESULT_FROM_COROUTINE_OBJECT
        result_t<void> m_result;
#endif
#if USE_COROUTINE_PROMISE_TYPE_LINK_ADMIN
        async_task_base<void>* m_coroutine_object = nullptr;
        bool m_coroutine_valid = false;
#endif
    }; // struct promise_task_type

    // ---------------------------------------------------------------------
    // template<> class async_task<void>
    // ---------------------------------------------------------------------

    /**
     * @brief class async_task<void>
     */
    template<>
    class async_task<void> : public async_task_base<void>
    {
    public:
        using handle_type = typename async_task_base<void>::handle_type;

        struct promise_type;
        using handle_type_own = std::coroutine_handle<promise_type>;

        /**
         * @brief this constructor is called from promise_type::get_return_object()
         */
        async_task(handle_type h)
            : async_task_base<void>(h)
        {
            clprint(PRI2, "%p: async_task<void>::async_task(handle_type h)\n", this);
        }

        /**
         * @brief this constructor can be used to construct a "placeholder" async_task object
         * to which a "real" async_task object (constructed by the previous constuctor)
         * will be assigned.
         */
        async_task() = default;

        /**
         * @brief start is a dummy function for eager start coroutines, but it required because
         * of its call in when_all and when_any.
         */
        void start() override_if_async_base
        {
        }

        auto operator co_await() noexcept
        {
            class awaiter
            {
            public:
                awaiter(async_task& async_task_)
                    : m_async_task(async_task_)
                {
                }

                bool await_ready()
                {
#if !USE_RESULT_FROM_COROUTINE_OBJECT
                    const bool ready = m_async_task.m_coro_handle.promise().m_result.is_ready();
#else
                    const bool ready = m_async_task.is_ready();
#endif
                    clprint(PRI2, "%p: async_task<void>::await_ready(): return %d;\n", this, ready);
                    return ready;
                }

#if USE_AWAITER_AWAIT_SUSPEND_RETURNS_BOOL
                bool await_suspend(std::coroutine_handle<> h)
                {
                    clprint(PRI2, "%p: async_task<void>::await_suspend(std::coroutine_handle<> h)\n", this);
                    m_async_task.m_coro_handle.promise().m_continuation = h;
                    return true;
                }
#elif USE_AWAITER_AWAIT_SUSPEND_RETURNS_HANDLE
                std::coroutine_handle<> await_suspend(std::coroutine_handle<> h)
                {
                    clprint(PRI2, "%p: async_task<void>::await_suspend(std::coroutine_handle<> h)\n", this);
                    m_async_task.m_coro_handle.promise().m_continuation = h;
                    return std::noop_coroutine();
                }
#else
                void await_suspend(std::coroutine_handle<> h)
                {
                    clprint(PRI2, "%p: async_task<void>::await_suspend(std::coroutine_handle<> h)\n", this);
                    m_async_task.m_coro_handle.promise().m_continuation = h;
                }
#endif

                void await_resume()
                {
                    clprint(PRI2, "%p: async_task<void>::await_resume()\n", this);
                    // Could 'retrieve' an exception
#if !USE_RESULT_FROM_COROUTINE_OBJECT
                    m_async_task.m_coro_handle.promise().get_result_promise();
#else
                    m_async_task.m_result.retrieve_result();
#endif
                }

            private:
                async_task& m_async_task;
            };

            return awaiter{ *this };
        }

        struct promise_type : public promise_task_type<void>
        {
            friend class async_task;

            auto get_return_object()
            {
                clprint(PRI2, "%p: async_task<void>::promise_type::get_return_object()\n", this);
                return async_task<void>{handle_type::from_promise(*this)};
            }

            auto initial_suspend()
            {
                clprint(PRI2, "%p: async_task<void>::promise_type::initial_suspend()\n", this);
                return std::suspend_never{};
            }

			auto final_suspend() noexcept
            {
                clprint(PRI2, "%p: async_task<TYPE>::promise_type::final_suspend()\n", this);
                return final_awaiter<handle_type_own>{};
            }

        }; // struct promise_type

    }; // template<> class async_task<void>

    // ---------------------------------------------------------------------
    // template<> class async_ltask<void>
    // ---------------------------------------------------------------------

    /**
     * @brief class async_ltask<void>
     */
    template<>
    class async_ltask<void> : public async_task_base<void>
    {
    public:
        using handle_type = typename async_task_base<void>::handle_type;

        struct promise_type;
        using handle_type_own = std::coroutine_handle<promise_type>;

        /**
         * @brief this constructor is called from promise_type::get_return_object()
         */
        async_ltask(handle_type h)
            : async_task_base<void>(h)
        {
            clprint(PRI2, "%p: async_ltask<void>::async_ltask(handle_type h)\n", this);
        }

        /**
         * @brief this constructor can be used to construct a "placeholder" async_task object
         * to which a "real" async_task object (constructed by the previous constuctor)
         * will be assigned.
         */
        async_ltask() = default;

        /**
         * @brief start starts a lazy coroutine.
         */
        void start() override_if_async_base
        {
            this->baseStart();
        }

        auto operator co_await() noexcept
        {
            class awaiter
            {
            public:
                awaiter(async_ltask& async_ltask_)
                    : m_async_ltask(async_ltask_)
                {
                }

                bool await_ready()
                {
#if !USE_RESULT_FROM_COROUTINE_OBJECT
                    const bool ready = m_async_ltask.m_coro_handle.promise().m_result.is_ready();
#else
                    const bool ready = m_async_ltask.is_ready();
#endif
                    clprint(PRI2, "%p: async_ltask<void>::await_ready(): return %d;\n", this, ready);
                    return ready;
                }

#if USE_AWAITER_AWAIT_SUSPEND_RETURNS_BOOL
                bool await_suspend(std::coroutine_handle<> h)
                {
                    clprint(PRI2, "%p: async_ltask<void>::await_suspend(std::coroutine_handle<> h)\n", this);
                    m_async_ltask.m_coro_handle.promise().m_continuation = h;
                    clprint(PRI2, "%p: async_ltask<void>::await_suspend(std::coroutine_handle<> h)\n"
                        "\tm_async_ltask.m_coro_handle.resume()\n", this);
                    m_async_ltask.m_coro_handle.resume();
                    return true;
                }
#elif USE_AWAITER_AWAIT_SUSPEND_RETURNS_HANDLE
                std::coroutine_handle<> await_suspend(std::coroutine_handle<> h)
                {
                    clprint(PRI2, "%p: async_ltask<void>::await_suspend(std::coroutine_handle<> h)\n", this);
                    m_async_ltask.m_coro_handle.promise().m_continuation = h;
                    clprint(PRI2, "%p: async_ltask<void>::await_suspend(std::coroutine_handle<> h)\n"
                        "\tm_async_ltask.m_coro_handle.resume()\n", this);
                    return m_async_ltask.m_coro_handle;
                }
#else
                void await_suspend(std::coroutine_handle<> h)
                {
                    clprint(PRI2, "%p: async_ltask<void>::await_suspend(std::coroutine_handle<> h)\n", this);
                    m_async_ltask.m_coro_handle.promise().m_continuation = h;
                    clprint(PRI2, "%p: async_ltask<void>::await_suspend(std::coroutine_handle<> h)\n"
                                  "\tm_async_ltask.m_coro_handle.resume()\n", this);
                    m_async_ltask.m_coro_handle.resume();
                }
#endif

                void await_resume()
                {
                    clprint(PRI2, "%p: async_ltask<void>::await_resume()\n", this);
                    // Could 'retrieve' an exception
#if !USE_RESULT_FROM_COROUTINE_OBJECT
                    m_async_ltask.m_coro_handle.promise().get_result_promise();
#else
                    m_async_ltask.m_result.retrieve_result();
#endif
                }

            private:
                async_ltask& m_async_ltask;
            };

            return awaiter{ *this };
        }

        struct promise_type : public promise_task_type<void> 
        {
            friend class async_ltask;

            auto get_return_object()
            {
                clprint(PRI2, "%p: async_ltask<void>::promise_type::get_return_object()\n", this);
                return async_ltask<void>{handle_type::from_promise(*this)};
            }

            auto initial_suspend()
            {
                clprint(PRI2, "%p: async_ltask<void>::promise_type::initial_suspend()\n", this);
                return std::suspend_always{};
            }

			auto final_suspend() noexcept
            {
                clprint(PRI2, "%p: async_task<TYPE>::promise_type::final_suspend()\n", this);
                return final_awaiter<handle_type_own>{};
            }

        }; // struct promise_type

    }; // template<> class async_ltask<void> 

} // namespace corolib

#endif
