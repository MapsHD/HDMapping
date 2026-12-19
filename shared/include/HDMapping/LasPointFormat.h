#pragma once

//! True when LAS point data format `point_data_format` has an RGB field (formats 2, 3, 5, 7, 8 and 10).
inline bool lasPointFormatHasRgb(int point_data_format)
{
    switch (point_data_format)
    {
    case 2:
    case 3:
    case 5:
    case 7:
    case 8:
    case 10:
        return true;
    default:
        return false;
    }
}
