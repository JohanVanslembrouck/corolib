// eg2_clt.cc - This is the source code of example 2 used in Chapter 2
//              "The Basics" of the omniORB user guide.
//
//              This is the client. The object reference is given as a
//              stringified IOR on the command line.
//
// Usage: eg2_clt
//        eg2_clt <object reference>
//

#include <echo.hh>

#include <iostream>
using namespace std;

#include "../common/iorfile.hh"

static void hello(Echo_ptr e)
{
  CORBA::String_var src = (const char*) "Hello!";

  CORBA::String_var dest = e->echoString(src);

  cout << "I said, \"" << (char*)src << "\"." << endl
       << "The Echo object replied, \"" << (char*)dest <<"\"." << endl;
}

//////////////////////////////////////////////////////////////////////

int main(int argc, char** argv)
{
  try {
    CORBA::ORB_var orb = CORBA::ORB_init(argc, argv);

    // Addition by Johan Vanslembrouck - begin
    char* ior;
    std::string ior2 = readServerAddress("./serverAddress.txt");
    if (ior2 != "")
        ior = (char *)ior2.c_str();
    else if (argc != 2) {
        cerr << "usage:  eg2_clt <object reference>" << endl;
        return 1;
    }
    else
        ior = argv[1];

    CORBA::Object_var obj = orb->string_to_object(ior);     // was argv[1] instead of ior   
    // Addition by Johan Vanslembrouck - end
    Echo_var echoref = Echo::_narrow(obj);

    if (CORBA::is_nil(echoref)) {
      cerr << "Can't narrow reference to type Echo (or it was nil)." << endl;
      return 1;
    }

    for (CORBA::ULong count=0; count<10; count++) 
      hello(echoref);

    orb->destroy();
  }
  catch (CORBA::TRANSIENT&) {
    cerr << "Caught system exception TRANSIENT -- unable to contact the "
         << "server." << endl;
  }
  catch (CORBA::SystemException& ex) {
    cerr << "Caught a CORBA::" << ex._name() << endl;
  }
  catch (CORBA::Exception& ex) {
    cerr << "Caught CORBA::Exception: " << ex._name() << endl;
  }
  return 0;
}
