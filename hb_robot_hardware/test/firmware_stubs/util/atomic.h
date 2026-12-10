#pragma once
#define ATOMIC_RESTORESTATE 0
#define ATOMIC_BLOCK(mode) for(bool test_atomic_once=true;test_atomic_once;test_atomic_once=false)
