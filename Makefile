CC = gcc
CFLAGS = -std=c99 -O2 -Wall -Wextra -Werror -fPIC

build-linux:
	$(CC) $(CFLAGS) -shared c/pid.c -o c/libpid.so

build-win:
	$(CC) -std=c99 -O2 -Wall -Wextra -Werror -shared c/pid.c -o c/pid.dll

clean:
	rm -f c/libpid.so c/pid.dll c/*.o