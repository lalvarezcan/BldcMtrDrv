/**
 * @file    Tools/SimServer/DesktopLauncher_Win32.c
 * @brief   Standalone Windows desktop application launcher for BldcMtrDrv SIL Studio.
 *
 * Launches the C99 SIL simulator engine invisibly in a Win32 Job Object on an
 * available loopback port and opens a dedicated, chromeless standalone app
 * window (no browser tabs, address bar, or toolbars) via the system Chromium
 * / Microsoft Edge App runtime. When the desktop window is closed, the Job
 * Object automatically terminates the simulator engine cleanly.
 *
 * Optional CLI flags:
 *   --browser          Open in the default web browser tab instead of app window
 *   --port <num>       Preferred localhost port (default 8080, auto-falls back)
 *   --web-dir <path>   Explicit frontend directory override
 */

#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <shellapi.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/**
 * @brief Check whether a regular file exists at the given Windows path.
 *
 * @param[in] path Null-terminated ANSI filesystem path to inspect.
 * @return Non-zero (1) if the path exists and is not a directory; 0 otherwise.
 */
static int FileExistsA(const char *path)
{
    DWORD attr = GetFileAttributesA(path);
    return (attr != INVALID_FILE_ATTRIBUTES && !(attr & FILE_ATTRIBUTE_DIRECTORY));
}

/**
 * @brief Check whether a directory exists at the given Windows path.
 *
 * @param[in] path Null-terminated ANSI filesystem path to inspect.
 * @return Non-zero (1) if the path exists and is a directory; 0 otherwise.
 */
static int DirExistsA(const char *path)
{
    DWORD attr = GetFileAttributesA(path);
    return (attr != INVALID_FILE_ATTRIBUTES && (attr & FILE_ATTRIBUTE_DIRECTORY));
}

/**
 * @brief Select an available TCP port on the loopback interface (127.0.0.1).
 *
 * Attempts to bind @p preferred_port first; if that port is already in use,
 * binds port 0 so the OS assigns a free ephemeral port and returns it.
 *
 * @param[in] preferred_port Desired TCP port number (e.g. 8080).
 * @return Available TCP port number on 127.0.0.1, or @p preferred_port if both probes fail.
 */
static int FindAvailablePort(int preferred_port)
{
    /* Probe preferred port first, then port 0 (OS-assigned ephemeral port) as fallback. */
    int candidates[2] = { preferred_port, 0 };
    for (int i = 0; i < 2; i++)
    {
        SOCKET s = socket(AF_INET, SOCK_STREAM, 0);
        if (s == INVALID_SOCKET) { continue; }

        struct sockaddr_in addr;
        memset(&addr, 0, sizeof(addr));
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = htons((u_short)candidates[i]);

        if (bind(s, (struct sockaddr *)&addr, sizeof(addr)) == 0)
        {
            int len = (int)sizeof(addr);
            /* Query the kernel-assigned port (essential when candidates[i] == 0). */
            if (getsockname(s, (struct sockaddr *)&addr, &len) == 0)
            {
                int port = (int)ntohs(addr.sin_port);
                closesocket(s);
                return port;
            }
        }
        closesocket(s);
    }
    return preferred_port;
}

/**
 * @brief Poll 127.0.0.1 until the SIL HTTP server begins accepting TCP connections.
 *
 * @param[in] port       Loopback TCP port the SIL server is expected to bind.
 * @param[in] timeout_ms Maximum wait duration in milliseconds before giving up.
 * @return 1 if a TCP connection succeeded within @p timeout_ms; 0 on timeout.
 */
static int WaitForServerReady(int port, int timeout_ms)
{
    int elapsed = 0;
    while (elapsed < timeout_ms)
    {
        SOCKET s = socket(AF_INET, SOCK_STREAM, 0);
        if (s != INVALID_SOCKET)
        {
            struct sockaddr_in addr;
            memset(&addr, 0, sizeof(addr));
            addr.sin_family = AF_INET;
            addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
            addr.sin_port = htons((u_short)port);
            if (connect(s, (struct sockaddr *)&addr, sizeof(addr)) == 0)
            {
                /* Server socket is listening and accepting connections. */
                closesocket(s);
                return 1;
            }
            closesocket(s);
        }
        /* Retry every 25 ms to keep startup latency low without busy-spinning. */
        Sleep(25);
        elapsed += 25;
    }
    return 0;
}

/**
 * @brief Resolve a browser executable path from the Windows App Paths registry key.
 *
 * Checks both HKEY_LOCAL_MACHINE and HKEY_CURRENT_USER hives and verifies that
 * the resolved file exists on disk.
 *
 * @param[in]  exe_name Executable filename to look up (e.g. "msedge.exe").
 * @param[out] out      Destination buffer receiving the resolved full path.
 * @param[in]  cap      Capacity of @p out in bytes.
 * @return 1 if a valid existing executable path was found; 0 otherwise.
 */
static int QueryRegAppPath(const char *exe_name, char *out, size_t cap)
{
    char key_path[256];
    snprintf(key_path, sizeof(key_path),
             "SOFTWARE\\Microsoft\\Windows\\CurrentVersion\\App Paths\\%s", exe_name);

    /* Prefer machine-wide registration before per-user registration. */
    HKEY roots[2] = { HKEY_LOCAL_MACHINE, HKEY_CURRENT_USER };
    for (int r = 0; r < 2; r++)
    {
        HKEY hk = NULL;
        if (RegOpenKeyExA(roots[r], key_path, 0, KEY_READ, &hk) == ERROR_SUCCESS)
        {
            DWORD type = 0;
            DWORD size = (DWORD)cap;
            /* Query the unnamed default value (NULL) which holds the full executable path. */
            LONG res = RegQueryValueExA(hk, NULL, NULL, &type, (LPBYTE)out, &size);
            RegCloseKey(hk);
            if (res == ERROR_SUCCESS && (type == REG_SZ || type == REG_EXPAND_SZ) && FileExistsA(out))
            {
                return 1;
            }
        }
    }
    return 0;
}

/**
 * @brief Locate a Chromium-based runtime supporting chromeless `--app` windows.
 *
 * Searches in priority order: Windows App Paths registry (Edge, Chrome, Brave),
 * standard Program Files install locations, and per-user `%LOCALAPPDATA%` Chrome.
 *
 * @param[out] out Destination buffer receiving the executable path.
 * @param[in]  cap Capacity of @p out in bytes.
 * @return 1 if a supported browser runtime was found; 0 otherwise.
 */
static int FindAppWindowRuntime(char *out, size_t cap)
{
    /* 1. Try Windows App Paths registry (Edge preferred on Windows, then Chrome/Brave). */
    static const char *k_reg_names[] = { "msedge.exe", "chrome.exe", "brave.exe" };
    for (size_t i = 0; i < sizeof(k_reg_names) / sizeof(k_reg_names[0]); i++)
    {
        if (QueryRegAppPath(k_reg_names[i], out, cap))
        {
            return 1;
        }
    }

    /* 2. Fall back to well-known system-wide installation directories. */
    static const char *k_paths[] = {
        "C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe",
        "C:\\Program Files\\Microsoft\\Edge\\Application\\msedge.exe",
        "C:\\Program Files\\Google\\Chrome\\Application\\chrome.exe",
        "C:\\Program Files (x86)\\Google\\Chrome\\Application\\chrome.exe",
        "C:\\Program Files\\BraveSoftware\\Brave-Browser\\Application\\brave.exe"
    };
    for (size_t i = 0; i < sizeof(k_paths) / sizeof(k_paths[0]); i++)
    {
        if (FileExistsA(k_paths[i]))
        {
            snprintf(out, cap, "%s", k_paths[i]);
            return 1;
        }
    }

    /* 3. Finally check per-user Chrome installation under LOCALAPPDATA. */
    const char *local_app = getenv("LOCALAPPDATA");
    if (local_app && local_app[0] != '\0')
    {
        snprintf(out, cap, "%s\\Google\\Chrome\\Application\\chrome.exe", local_app);
        if (FileExistsA(out)) { return 1; }
    }
    return 0;
}

/**
 * @brief Locate the companion SIL server executable and web frontend directory.
 *
 * Resolves `bldcmtrdrv_sim_server.exe` next to the launcher (or in `build/`)
 * and finds `index.html` either in @p web_override or standard relative paths.
 *
 * @param[in]  exe_dir      Directory containing this launcher executable.
 * @param[in]  web_override Optional CLI `--web-dir` override (may be empty/NULL).
 * @param[out] server_exe   Destination buffer for the SIL server executable path.
 * @param[in]  server_cap   Capacity of @p server_exe in bytes.
 * @param[out] web_dir      Destination buffer for the canonical web frontend directory.
 * @param[in]  web_cap      Capacity of @p web_dir in bytes.
 * @return 1 if both the server binary and frontend directory were found; 0 otherwise.
 */
static int LocateAssets(const char *exe_dir,
                        const char *web_override,
                        char *server_exe, size_t server_cap,
                        char *web_dir, size_t web_cap)
{
    /* Look for the SIL backend adjacent to the launcher, then under build/. */
    snprintf(server_exe, server_cap, "%s\\bldcmtrdrv_sim_server.exe", exe_dir);
    if (!FileExistsA(server_exe))
    {
        snprintf(server_exe, server_cap, "%s\\build\\bldcmtrdrv_sim_server.exe", exe_dir);
        if (!FileExistsA(server_exe)) { return 0; }
    }

    /* Honor an explicit --web-dir override if it points to an existing directory. */
    if (web_override && web_override[0] != '\0' && DirExistsA(web_override))
    {
        snprintf(web_dir, web_cap, "%s", web_override);
        return 1;
    }

    /* Probe standard relative layouts (repo root, build/, build/Release/, packaged). */
    char cand[MAX_PATH * 2];
    const char *rel_paths[] = {
        "Tools\\SimServer\\web",
        "..\\Tools\\SimServer\\web",
        "..\\..\\Tools\\SimServer\\web",
        "web"
    };
    for (size_t i = 0; i < sizeof(rel_paths) / sizeof(rel_paths[0]); i++)
    {
        snprintf(cand, sizeof(cand), "%s\\%s", exe_dir, rel_paths[i]);
        char index_path[MAX_PATH * 2 + 32];
        snprintf(index_path, sizeof(index_path), "%s\\index.html", cand);
        if (FileExistsA(index_path))
        {
            GetFullPathNameA(cand, (DWORD)web_cap, web_dir, NULL);
            return 1;
        }
    }
    return 0;
}

/**
 * @brief Win32 GUI entry point for the BldcMtrDrv SIL Studio desktop launcher.
 *
 * Parses optional CLI flags (`--browser`, `--port`, `--web-dir`), spawns the
 * C99 SIL server invisibly inside a kill-on-close Win32 Job Object, waits for
 * loopback readiness, and launches either a dedicated chromeless Edge/Chromium
 * `--app` window or the default system browser. Blocks until the UI closes and
 * tears down the backend process cleanly.
 *
 * @param[in] hInstance     Handle to the current application instance (unused).
 * @param[in] hPrevInstance Handle to the previous instance (always NULL, unused).
 * @param[in] lpCmdLine     ANSI command-line string (unused; parsed via wide API).
 * @param[in] nCmdShow      Initial window show state (unused).
 * @return 0 on normal exit; 1 if initialization, asset discovery, or server startup fails.
 */
int WINAPI WinMain(HINSTANCE hInstance, HINSTANCE hPrevInstance, LPSTR lpCmdLine, int nCmdShow)
{
    (void)hInstance;
    (void)hPrevInstance;
    (void)lpCmdLine;
    (void)nCmdShow;

    int browser_mode = 0;
    int preferred_port = 8080;
    char web_override[MAX_PATH] = { 0 };

    /* Parse optional CLI arguments */
    int argc = 0;
    LPWSTR *wargv = CommandLineToArgvW(GetCommandLineW(), &argc);
    if (wargv)
    {
        for (int i = 1; i < argc; i++)
        {
            char arg[MAX_PATH];
            WideCharToMultiByte(CP_ACP, 0, wargv[i], -1, arg, (int)sizeof(arg), NULL, NULL);
            if (strcmp(arg, "--browser") == 0)
            {
                browser_mode = 1;
            }
            else if (strcmp(arg, "--port") == 0 && i + 1 < argc)
            {
                char val[32];
                WideCharToMultiByte(CP_ACP, 0, wargv[++i], -1, val, (int)sizeof(val), NULL, NULL);
                int p = atoi(val);
                if (p > 0 && p < 65535) { preferred_port = p; }
            }
            else if (strcmp(arg, "--web-dir") == 0 && i + 1 < argc)
            {
                WideCharToMultiByte(CP_ACP, 0, wargv[++i], -1, web_override, (int)sizeof(web_override), NULL, NULL);
            }
        }
        LocalFree(wargv);
    }

    char exe_path[MAX_PATH] = { 0 };
    GetModuleFileNameA(NULL, exe_path, MAX_PATH);
    char exe_dir[MAX_PATH] = { 0 };
    snprintf(exe_dir, sizeof(exe_dir), "%s", exe_path);
    char *slash = strrchr(exe_dir, '\\');
    if (slash) { *slash = '\0'; }

    char server_exe[MAX_PATH * 2] = { 0 };
    char web_dir[MAX_PATH * 2] = { 0 };
    if (!LocateAssets(exe_dir, web_override, server_exe, sizeof(server_exe), web_dir, sizeof(web_dir)))
    {
        MessageBoxA(NULL,
                    "Could not find bldcmtrdrv_sim_server.exe or Tools\\SimServer\\web.\n"
                    "Please rebuild the project with CMake first.",
                    "BldcMtrDrv SIL Studio", MB_OK | MB_ICONERROR);
        return 1;
    }

    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0)
    {
        MessageBoxA(NULL, "Winsock initialization failed.", "BldcMtrDrv SIL Studio", MB_OK | MB_ICONERROR);
        return 1;
    }

    int port = FindAvailablePort(preferred_port);

    /* Create a Win32 Job Object with KILL_ON_JOB_CLOSE so even an unexpected
     * launcher crash or Task Manager termination automatically reaps the SIL server. */
    HANDLE hJob = CreateJobObjectA(NULL, NULL);
    if (hJob)
    {
        JOBOBJECT_EXTENDED_LIMIT_INFORMATION jeli;
        memset(&jeli, 0, sizeof(jeli));
        jeli.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
        SetInformationJobObject(hJob, JobObjectExtendedLimitInformation, &jeli, sizeof(jeli));
    }

    /* Spawn the C99 SIL backend invisibly (CREATE_NO_WINDOW) and suspended
     * (CREATE_SUSPENDED) so it can be bound to the Job Object before its first
     * instruction executes, avoiding any orphan-process race window. */
    char srv_cmd[MAX_PATH * 4];
    snprintf(srv_cmd, sizeof(srv_cmd), "\"%s\" --port %d --web-dir \"%s\"", server_exe, port, web_dir);

    STARTUPINFOA srv_si;
    PROCESS_INFORMATION srv_pi;
    memset(&srv_si, 0, sizeof(srv_si));
    memset(&srv_pi, 0, sizeof(srv_pi));
    srv_si.cb = sizeof(srv_si);

    if (!CreateProcessA(NULL, srv_cmd, NULL, NULL, FALSE,
                        CREATE_NO_WINDOW | CREATE_SUSPENDED,
                        NULL, exe_dir, &srv_si, &srv_pi))
    {
        if (hJob) { CloseHandle(hJob); }
        WSACleanup();
        MessageBoxA(NULL, "Failed to start bldcmtrdrv_sim_server.exe.", "BldcMtrDrv SIL Studio", MB_OK | MB_ICONERROR);
        return 1;
    }

    /* Bind backend to Job Object, then resume its main thread and release thread handle. */
    if (hJob)
    {
        AssignProcessToJobObject(hJob, srv_pi.hProcess);
    }
    ResumeThread(srv_pi.hThread);
    CloseHandle(srv_pi.hThread);

    /* Wait up to 5 s for the HTTP listener to come up before opening the UI. */
    if (!WaitForServerReady(port, 5000))
    {
        TerminateProcess(srv_pi.hProcess, 1);
        CloseHandle(srv_pi.hProcess);
        if (hJob) { CloseHandle(hJob); }
        WSACleanup();
        MessageBoxA(NULL, "SIL backend did not respond on localhost.", "BldcMtrDrv SIL Studio", MB_OK | MB_ICONERROR);
        return 1;
    }

    char url[128];
    snprintf(url, sizeof(url), "http://127.0.0.1:%d", port);

    char runtime_exe[MAX_PATH * 2] = { 0 };
    int launched_desktop = 0;

    if (!browser_mode && FindAppWindowRuntime(runtime_exe, sizeof(runtime_exe)))
    {
        /* Use a dedicated persistent profile for the primary window so theme/size
         * persist and the app runs as an independent window process without tabs. */
        const char *local_app = getenv("LOCALAPPDATA");
        char base_dir[MAX_PATH * 2];
        if (local_app && local_app[0] != '\0')
        {
            snprintf(base_dir, sizeof(base_dir), "%s\\BldcMtrDrvSILStudio", local_app);
        }
        else
        {
            snprintf(base_dir, sizeof(base_dir), "%s\\BldcMtrDrvSILStudio", exe_dir);
        }
        CreateDirectoryA(base_dir, NULL);

        /* Named session mutex arbitrates ownership of the shared persistent profile:
         * if a second instance starts concurrently, it receives a PID-scoped profile
         * so Chromium spawns an independent process instead of delegating to the first
         * instance and exiting immediately (which would prematurely terminate our server). */
        HANDLE hMutex = CreateMutexA(NULL, FALSE, "Local\\BldcMtrDrvSILStudio_PrimaryProfile");
        int is_primary = (hMutex != NULL && GetLastError() != ERROR_ALREADY_EXISTS);

        char profile_dir[MAX_PATH * 2 + 64];
        if (is_primary)
        {
            snprintf(profile_dir, sizeof(profile_dir), "%s\\AppProfile", base_dir);
        }
        else
        {
            snprintf(profile_dir, sizeof(profile_dir), "%s\\AppProfile_%lu",
                     base_dir, (unsigned long)GetCurrentProcessId());
        }

        /* Launch Edge/Chromium in chromeless --app mode with hardware-accelerated
         * 2D canvas rendering for 60 FPS oscilloscope traces and Edge chrome disabled. */
        char app_cmd[MAX_PATH * 6];
        snprintf(app_cmd, sizeof(app_cmd),
                 "\"%s\" --app=%s --window-size=1480,920 "
                 "--user-data-dir=\"%s\" "
                 "--no-first-run --no-default-browser-check "
                 "--disable-extensions --disable-sync "
                 "--enable-gpu-rasterization --enable-zero-copy "
                 "--enable-accelerated-2d-canvas --ignore-gpu-blocklist "
                 "--disable-features=msEdgeSidebarV2,msHubApps,msUndersideButton",
                 runtime_exe, url, profile_dir);

        STARTUPINFOA app_si;
        PROCESS_INFORMATION app_pi;
        memset(&app_si, 0, sizeof(app_si));
        memset(&app_pi, 0, sizeof(app_pi));
        app_si.cb = sizeof(app_si);

        if (CreateProcessA(NULL, app_cmd, NULL, NULL, FALSE, 0, NULL, exe_dir, &app_si, &app_pi))
        {
            launched_desktop = 1;
            CloseHandle(app_pi.hThread);
            /* Block silently until the user closes the standalone desktop window;
             * once it exits, execution falls through to stop the background SIL server. */
            WaitForSingleObject(app_pi.hProcess, INFINITE);
            CloseHandle(app_pi.hProcess);
        }

        if (hMutex) { CloseHandle(hMutex); }
    }

    if (!launched_desktop)
    {
        /* Fallback or explicit --browser mode: open default browser and keep server alive */
        ShellExecuteA(NULL, "open", url, NULL, NULL, SW_SHOWNORMAL);
        WaitForSingleObject(srv_pi.hProcess, INFINITE);
    }

    /* Clean shutdown of the background SIL server when desktop window closes */
    TerminateProcess(srv_pi.hProcess, 0);
    CloseHandle(srv_pi.hProcess);
    if (hJob) { CloseHandle(hJob); }
    WSACleanup();
    return 0;
}
