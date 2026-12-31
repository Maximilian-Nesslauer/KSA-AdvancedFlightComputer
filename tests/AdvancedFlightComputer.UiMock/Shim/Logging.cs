namespace Brutal.Logging;

public static class DefaultCategory
{
    /// <summary>Goes to the terminal, so a failed draw or solve shows its stack there.</summary>
    public static class Log
    {
        public static void Debug(string text) { }
        public static void Info(string text) => Console.WriteLine(text);
        public static void Warning(string text) => Console.WriteLine("WARNING " + text);
        public static void Error(string text) => Console.WriteLine("ERROR " + text);
    }
}
