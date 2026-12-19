#pragma once
#include <cstddef>
#include <cstdint>

// Exact rational form of clip(floor((pixel/255.0)*128+0.5),-128,127).
// Inputs are unsigned bytes; no input centering or extra channel swap.
inline int8_t quantize_pixel(uint8_t p)
{
    const unsigned q=(unsigned(p)*256u+255u)/510u;
    return int8_t(q>127u?127u:q);
}

inline bool fill_qvga_input(const uint8_t* bgr,size_t bytes,int width,int height,
                            int8_t* input,size_t input_bytes)
{
    if(!bgr || !input || width!=320 || height!=240 || bytes!=230400 || input_bytes!=307200)return false;
    for(size_t i=0;i<input_bytes;i++)input[i]=quantize_pixel(114);
    for(int y=0;y<240;y++)for(int x=0;x<320;x++) {
        const size_t src=(size_t(y)*320+x)*3;
        const size_t dst=(size_t(y+40)*320+x)*3;
        input[dst]=quantize_pixel(bgr[src+2]);
        input[dst+1]=quantize_pixel(bgr[src+1]);
        input[dst+2]=quantize_pixel(bgr[src]);
    }
    return true;
}
