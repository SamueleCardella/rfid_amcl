# pragma once 

// One phase reading of a known reference tag
struct TagReading {
    int index;      // tag index in RfidTagsInfo
    double phase;   // measured phase [rad], modulo 2*pi
};
