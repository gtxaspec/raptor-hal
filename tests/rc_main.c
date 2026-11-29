/* Runner for test_rc.c on the SDK families the main suite does not build */

#include "greatest.h"

extern SUITE(rc_suite);

GREATEST_MAIN_DEFS();

int main(int argc, char **argv)
{
    GREATEST_MAIN_BEGIN();
    RUN_SUITE(rc_suite);
    GREATEST_MAIN_END();
}
