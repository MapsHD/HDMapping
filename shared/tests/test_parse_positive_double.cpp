#include <doctest.h>

#include <HDMapping/ParsePositiveDouble.h>

#include <string>

TEST_CASE("parsePositiveDouble accepts positive decimal and scientific notation")
{
    CHECK(parsePositiveDouble("0.1") == 0.1);
    CHECK(parsePositiveDouble("+1e-1") == 0.1);
}

TEST_CASE("parsePositiveDouble rejects malformed, non-positive and out-of-range arguments")
{
    for (const char* input : { "", "xyz", "0.1oops", "0", "-1", "nan", "inf", "1e999", "1e-999" })
    {
        CAPTURE(std::string(input));
        CHECK_FALSE(parsePositiveDouble(input).has_value());
    }
}
