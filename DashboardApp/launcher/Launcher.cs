// BAYGO Dashboard launcher: starts the bundled Java runtime with the dashboard app, no console window.
using System;
using System.Diagnostics;
using System.IO;
using System.Reflection;
using System.Security.Cryptography;
using System.Text;
using System.Windows.Forms;

[assembly: AssemblyTitle("BAYGO Dashboard")]
[assembly: AssemblyDescription("BAYGO Dashboard and Auto Planner for FTC")]
[assembly: AssemblyCompany("BAYMAX Robotics")]
[assembly: AssemblyProduct("BAYGO")]
[assembly: AssemblyVersion("2.6.0.0")]
[assembly: AssemblyFileVersion("2.6.0.0")]

static class Launcher
{
    [STAThread]
    static int Main(string[] args)
    {
        string home = AppDomain.CurrentDomain.BaseDirectory.TrimEnd('\\');
        if (!File.Exists(Path.Combine(home, "runtime", "bin", "javaw.exe")))
        {
            MessageBox.Show("The Java runtime is missing:\n" + Path.Combine(home, "runtime", "bin", "javaw.exe")
                + "\n\nUnzip the whole \"BAYGO Dashboard\" folder again.",
                "BAYGO Dashboard", MessageBoxButtons.OK, MessageBoxIcon.Error);
            return 1;
        }

        // Java cannot start from a folder whose name has letters outside the Windows code page
        // (for example Arabic letters on an English Windows: "could not find java.dll").
        // Such a folder is reached through an English-only junction instead.
        string runHome = IsAscii(home) ? home : AsciiLinkTo(home);
        if (runHome == null)
        {
            MessageBox.Show("BAYGO Dashboard cannot start from this folder because its name has non-English letters:\n"
                + home + "\n\nMove the \"BAYGO Dashboard\" folder to, for example, C:\\BAYGO and start it again.",
                "BAYGO Dashboard", MessageBoxButtons.OK, MessageBoxIcon.Error);
            return 1;
        }

        string java = Path.Combine(runHome, "runtime", "bin", "javaw.exe");
        string jars = Path.Combine(runHome, "app", "*");
        StringBuilder arguments = new StringBuilder();
        // Lean JVM: the dashboard often runs next to Fusion 360 / Android Studio on an 8 to 16 GB laptop.
        // C1 only and the serial GC need far less native memory than the defaults (a C2 compile
        // crashed the app once when the computer was nearly out of memory).
        arguments.Append("-Xms32m -Xmx512m -Xss512k -XX:+UseSerialGC -XX:TieredStopAtLevel=1 -XX:ReservedCodeCacheSize=64m ")
            .Append("-Dfile.encoding=UTF-8 -cp \"").Append(jars).Append("\" com.baymax.baygo.app.BaygoDashboardApp");
        foreach (string arg in args)
        {
            arguments.Append(" \"").Append(arg.Replace("\"", "")).Append('"');
        }
        ProcessStartInfo start = new ProcessStartInfo(java, arguments.ToString());
        start.UseShellExecute = false;
        start.WorkingDirectory = runHome;
        try
        {
            Process.Start(start);
        }
        catch (Exception error)
        {
            MessageBox.Show("Could not start BAYGO Dashboard:\n" + error.Message, "BAYGO Dashboard",
                MessageBoxButtons.OK, MessageBoxIcon.Error);
            return 1;
        }
        return 0;
    }

    static bool IsAscii(string text)
    {
        foreach (char c in text)
        {
            if (c > 126)
            {
                return false;
            }
        }
        return true;
    }

    /** An English-only junction (in Local AppData, else ProgramData) that leads to this folder, or null. */
    static string AsciiLinkTo(string home)
    {
        string[] roots =
        {
            Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
            Environment.GetFolderPath(Environment.SpecialFolder.CommonApplicationData)
        };
        foreach (string root in roots)
        {
            if (string.IsNullOrEmpty(root) || !IsAscii(root))
            {
                continue;
            }
            string link = Path.Combine(Path.Combine(root, "BAYGO"), "run-" + ShortHash(home));
            try
            {
                if (File.Exists(Path.Combine(link, "runtime", "bin", "javaw.exe")))
                {
                    return link;
                }
                if (Directory.Exists(link))
                {
                    Directory.Delete(link, false);   // a broken junction: removes the link only
                }
                Directory.CreateDirectory(Path.Combine(root, "BAYGO"));
                ProcessStartInfo mklink = new ProcessStartInfo("cmd.exe", "/c mklink /J \"" + link + "\" \"" + home + "\"");
                mklink.UseShellExecute = false;
                mklink.CreateNoWindow = true;
                using (Process process = Process.Start(mklink))
                {
                    process.WaitForExit(10000);
                }
                if (File.Exists(Path.Combine(link, "runtime", "bin", "javaw.exe")))
                {
                    return link;
                }
            }
            catch (Exception)
            {
                // try the next place
            }
        }
        return null;
    }

    static string ShortHash(string text)
    {
        using (SHA1 sha = SHA1.Create())
        {
            byte[] hash = sha.ComputeHash(Encoding.UTF8.GetBytes(text.ToLowerInvariant()));
            StringBuilder hex = new StringBuilder();
            for (int i = 0; i < 6; i++)
            {
                hex.Append(hash[i].ToString("x2"));
            }
            return hex.ToString();
        }
    }
}
