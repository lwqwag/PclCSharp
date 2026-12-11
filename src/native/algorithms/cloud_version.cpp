#include "pcl_csharp/cloud_api.h"

#include <pcl/pcl_config.h>

#include <cstring>

PCL_CSHARP_EXPORT int __stdcall cloudPclVersion(char* buffer, int capacity)
{
    if (!buffer || capacity <= 0)
        return pcl_csharp::invalid_argument;

    const char* version = PCL_VERSION_PRETTY;
    const int length = static_cast<int>(std::strlen(version));
    if (length + 1 > capacity)
        return -(length + 1);

    std::memcpy(buffer, version, static_cast<std::size_t>(length));
    buffer[length] = '\0';
    return 0;
}

PCL_CSHARP_EXPORT int __stdcall cloudPclVersionMajor()
{
    return PCL_MAJOR_VERSION;
}

PCL_CSHARP_EXPORT int __stdcall cloudPclVersionMinor()
{
    return PCL_MINOR_VERSION;
}

PCL_CSHARP_EXPORT int __stdcall cloudPclVersionRevision()
{
    return PCL_REVISION_VERSION;
}

PCL_CSHARP_EXPORT int __stdcall cloudPclVersionNumber()
{
    return PCL_VERSION;
}
