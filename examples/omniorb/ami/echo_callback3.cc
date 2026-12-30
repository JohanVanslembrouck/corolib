// AMI callback echo example. Use as a client to echo/eg2_impl
//
// Usage: echo_callback3
//        echo_callback3 <object reference>
//
// This is a variant of echo_callback.cc that invokes NR_ITERATIONS
// asynchronous operations in a loop.
// In contrast to echo_callback2.cc, echo_callback3.cc 
// uses a dedicated EchoHandler_i object for every operation invocation.
// Although this leads to extra object creations,
// it is the preferred implementation, especially if
// an EchoHandler_i object contains data members that
// contain information specific to each invocation.
//

#include <echo_ami.hh>

#include <iostream>
#include <fstream>
#include <string>
using namespace std;

#include "../common/iorfile.hh"     // Added by Johan Vanslembrouck

// Default iterations.
const CORBA::ULong NR_ITERATIONS = 20;

class EchoHandler_i : public virtual POA_AMI_EchoHandler
{
public:
  inline EchoHandler_i() { }
  virtual ~EchoHandler_i() { }

  void echoString(const char* ami_return_val);
  void echoString_excep(Messaging::ExceptionHolder* excep_holder);
};

void
EchoHandler_i::echoString(const char* ami_return_val)
{
  cout << "echoString return: " << ami_return_val << endl;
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


//////////////////////////////////////////////////////////////////////

std::string compose_string(CORBA::ULong i)
{
    std::string str = "Hello async ";
    str += std::to_string(i);
    str += "!";
    return str;
}

int main(int argc, char** argv)
{
  try {
    CORBA::ORB_var orb = CORBA::ORB_init(argc, argv);

    // Addition by Johan Vanslembrouck - begin
    char* ior;
    std::string ior2 = readServerAddress("../echo/serverAddress.txt");
    if (ior2 != "")
        ior = (char*)ior2.c_str();
    else if (argc != 2) {
        cerr << "usage:  echo_callback <object reference>" << endl;
        return 1;
    }
    else
        ior = argv[1];

    // Get reference to Echo object
    CORBA::Object_var obj = orb->string_to_object(ior);     // was argv[1] instead of ior
    // Addition by Johan Vanslembrouck - end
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

	for (CORBA::ULong i = 0; i < NR_ITERATIONS; ++i)
    {
		// Create an EchoHandler object to receive the callback
		PortableServer::Servant_var<EchoHandler_i> handler_svt = new EchoHandler_i;
		AMI_EchoHandler_var handler = handler_svt->_this();
	
        std::string str = compose_string(i);
		// Make the asynchronous call
		echoref->sendc_echoString(handler, str.c_str());
        // Without the following statement, ../echo/eg2_impl handles the requests
        // in a more or less random order.
		//std::this_thread::sleep_for(std::chrono::milliseconds(10));
	}

    // Wait for a while -- the call should complete within this time
    omni_thread::sleep(1);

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
