Every program in these documents, saved as a file. Each one was compiled with
-std=c11 -Wall -Wextra -Werror and run; the output printed in the document is
what it produced (ex17 prints "Windows" on Windows and "Linux or similar" on a Pi).

Compile one:      gcc -std=c11 -Wall -Wextra ex10_pointers.c -o ex10 -lm
Several files:    gcc -std=c11 -Wall -Wextra ex15_modules/main.c ex15_modules/geometry.c -o ex15 -lm
With threads:     gcc -std=c11 -Wall -Wextra ex29_threads.c -o ex29 -pthread
ex28 takes arguments:  ./ex28 --voxel 0.25 --no-imu
