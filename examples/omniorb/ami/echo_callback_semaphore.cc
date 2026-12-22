// AMI callback echo example. Use as a client to echo/eg2_impl
//
// Usage: echo_callback_semaphore
//        echo_callback_semaphore <object reference>
// 
// Johan Vanslembrouck: This variant of echo_callback uses a semaphore
//                      to signal the completion of the AMI to the main program.
//

#include <echo_ami.hh>

#include <iostream>
#include <fstream>
#include <condition_variable>
#include <mutex>

using namespace std;

#include "../common/iorfile.hh"

class semaphore_t
{
public:
    void acquire()
    {
        std::unique_lock<std::mutex> lock(mu);
        while (!done) {
            cv.wait(lock);
        }
    }

    void release()
    {
        std::lock_guard<std::mutex> lock(mu);
        done = true;
        cv.notify_one();
    }

private:
    std::mutex mu;
    std::condition_variable cv;
    bool done = false;
};

class EchoHandler_i : public virtual POA_AMI_EchoHandler
{
public:
  inline EchoHandler_i(semaphore_t& sema) : sema_(sema) {};
  virtual ~EchoHandler_i() {}

  void echoString(const char* ami_return_val);
  void echoString_excep(Messaging::ExceptionHolder* excep_holder);

private:
    semaphore_t& sema_;
};

void
EchoHandler_i::echoString(const char* ami_return_val)
{
  cout << "echoString return: " << ami_return_val << endl;
  sema_.release();
}

void
EchoHandler_i::echoString_excep(Messaging::ExceptionHolder* excep_holder)
{
  try {
    excep_holder->raise_exception();
  }
  catch (CORBA::Exception& ex) {
    cout << "echoString exception: " << ex._name() << endl;
  }
}

void mainfunction(Echo_var& echoref)
{
    semaphore_t sema;

    // Create an EchoHandler object to receive the callback
    PortableServer::Servant_var<EchoHandler_i> handler_svt = new EchoHandler_i(sema);
    AMI_EchoHandler_var handler = handler_svt->_this();

    // Make the asynchronous call
    echoref->sendc_echoString(handler, "Hello async!");

    sema.acquire();
}

//////////////////////////////////////////////////////////////////////

int main(int argc, char** argv)
{
  try {
    CORBA::ORB_var orb = CORBA::ORB_init(argc, argv);

    char* ior;
    std::string ior2 = readServerAddress("../echo/serverAddress.txt");
    if (ior2 != "")
        ior = (char*)ior2.c_str();
    else if (argc != 2) {
        cerr << "usage:  echo_callback2 <object reference>" << endl;
        return 1;
    }
    else
        ior = argv[1];

    // Get reference to Echo object
    CORBA::Object_var obj = orb->string_to_object(ior);
    Echo_var echoref = Echo::_narrow(obj);

    if (CORBA::is_nil(echoref)) {
      cerr << "Can't narrow reference to type Echo (or it was nil)." << endl;
      return 1;
    }

    // Resolve and activate the Root POA
    CORBA::Object_var poa_obj = orb->resolve_initial_references("RootPOA");
    PortableServer::POA_var poa = PortableServer::POA::_narrow(poa_obj);
    PortableServer::POAManager_var pman = poa->the_POAManager();
    pman->activate();

#if 0
    semaphore_t sema;

    // Create an EchoHandler object to receive the callback
    PortableServer::Servant_var<EchoHandler_i> handler_svt = new EchoHandler_i(sema);
    AMI_EchoHandler_var handler = handler_svt->_this();

    // Make the asynchronous call
    echoref->sendc_echoString(handler, "Hello async!");

    sema.acquire();
#else
    mainfunction(echoref);
#endif

    orb->destroy();
  }
  catch(CORBA::TRANSIENT&) {
    cerr << "Caught system exception TRANSIENT -- unable to contact the "
         << "server." << endl;
  }
  catch(CORBA::SystemException& ex) {
    cerr << "Caught a CORBA::" << ex._name() << endl;
  }
  catch(CORBA::Exception& ex) {
    cerr << "Caught CORBA::Exception: " << ex._name() << endl;
  }
  return 0;
}
