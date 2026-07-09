#ifndef MOBILE_BASE_HARDWARE__VISIBILITY_CONTROL_H_
#define MOBILE_BASE_HARDWARE__VISIBILITY_CONTROL_H_

#if defined _WIN32 || defined __CYGWIN__
  #ifdef __GNUC__
    #define MOBILE_BASE_HARDWARE_EXPORT __attribute__ ((dllexport))
    #define MOBILE_BASE_HARDWARE_IMPORT __attribute__ ((dllimport))
  #else
    #define MOBILE_BASE_HARDWARE_EXPORT __declspec(dllexport)
    #define MOBILE_BASE_HARDWARE_IMPORT __declspec(dllimport)
  #endif
  #ifdef MOBILE_BASE_HARDWARE_BUILDING_DLL
    #define MOBILE_BASE_HARDWARE_PUBLIC MOBILE_BASE_HARDWARE_EXPORT
  #else
    #define MOBILE_BASE_HARDWARE_PUBLIC MOBILE_BASE_HARDWARE_IMPORT
  #endif
  #define MOBILE_BASE_HARDWARE_PUBLIC_TYPE MOBILE_BASE_HARDWARE_PUBLIC
  #define MOBILE_BASE_HARDWARE_LOCAL
#else
  #define MOBILE_BASE_HARDWARE_EXPORT __attribute__ ((visibility("default")))
  #define MOBILE_BASE_HARDWARE_IMPORT
  #if __GNUC__ >= 4
    #define MOBILE_BASE_HARDWARE_PUBLIC __attribute__ ((visibility("default")))
    #define MOBILE_BASE_HARDWARE_LOCAL  __attribute__ ((visibility("hidden")))
  #else
    #define MOBILE_BASE_HARDWARE_PUBLIC
    #define MOBILE_BASE_HARDWARE_LOCAL
  #endif
  #define MOBILE_BASE_HARDWARE_PUBLIC_TYPE
#endif

#endif  // MOBILE_BASE_HARDWARE__VISIBILITY_CONTROL_H_
