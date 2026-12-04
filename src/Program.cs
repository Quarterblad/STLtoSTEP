using System;
using System.Globalization;
using System.IO;
using System.Text;
using System.Threading;
using System.Windows.Forms;

namespace StlToStep
{
    internal static class Program
    {
        [STAThread]
        private static int Main(string[] args)
        {
            CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
            bool cli = Path.GetFileNameWithoutExtension(Application.ExecutablePath).EndsWith(".Cli", StringComparison.OrdinalIgnoreCase);
            if (cli || args.Length > 1 || (args.Length == 1 && args[0].StartsWith("--", StringComparison.Ordinal)))
                return RunCli(args);
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            Application.Run(new MainForm(args.Length == 1 ? args[0] : null));
            return 0;
        }

        internal static double UnitScale(string unit)
        {
            switch (unit)
            {
                case "mm": return 1;
                case "cm": return 10;
                case "m": return 1000;
                case "in": return 25.4;
                default: throw new ArgumentException("Единицы STL должны быть mm, cm, m или in.");
            }
        }

        private static int RunCli(string[] args)
        {
            Console.OutputEncoding = new UTF8Encoding(false);
            if (args.Length == 0 || (args.Length == 1 && args[0] == "--help"))
            {
                Console.WriteLine("StlToStep.Cli <input.stl> <output.step> [--mode mesh|cad] [--compute cpu|gpu] [--units mm|cm|m|in] [--tolerance 0.001]\n" +
                    "CAD options: [--fit on|off] [--fit-tolerance 0.02] [--single-face on|off] [--reduce on|off]");
                return 0;
            }
            using (var cancel = new CancellationTokenSource())
            {
                ConsoleCancelEventHandler handler = (sender, e) => { e.Cancel = true; cancel.Cancel(); };
                Console.CancelKeyPress += handler;
                try
                {
                    if (args.Length < 2 || args.Length % 2 != 0) throw new ArgumentException("См. --help для формата команды.");
                    var settings = new Settings { Input = args[0], Output = args[1] };
                    for (int i = 2; i < args.Length; i += 2)
                    {
                        string value = args[i + 1].ToLowerInvariant();
                        switch (args[i])
                        {
                            case "--mode":
                                if (value != "mesh" && value != "cad") throw new ArgumentException("Введите --mode mesh или cad.");
                                settings.Rebuild = value == "cad";
                                break;
                            case "--compute":
                                if (value != "cpu" && value != "gpu") throw new ArgumentException("Введите --compute cpu или gpu.");
                                settings.Compute = value == "cpu" ? Compute.Cpu : Compute.Gpu;
                                break;
                            case "--units": settings.Scale = UnitScale(value); break;
                            case "--fit": settings.Fit = ReadToggle(args[i], value); break;
                            case "--single-face": settings.Continuous = ReadToggle(args[i], value); break;
                            case "--reduce": settings.Reduce = ReadToggle(args[i], value); break;
                            case "--fit-tolerance":
                                if (!double.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out settings.FitTolerance))
                                    throw new ArgumentException("Введите числовой допуск подгонки в миллиметрах.");
                                break;
                            case "--tolerance":
                                if (!double.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out settings.Tolerance))
                                    throw new ArgumentException("Введите числовой допуск в миллиметрах.");
                                break;
                            default: throw new ArgumentException("Неизвестный параметр " + args[i] + ".");
                        }
                    }
                    Result result = Converter.Convert(settings, null, cancel.Token);
                    Console.WriteLine(result.Summary);
                    Console.WriteLine(result.Backend);
                    Console.WriteLine(result.Timings);
                    return 0;
                }
                catch (OperationCanceledException) { Console.Error.WriteLine("Отменено."); return 2; }
                catch (Exception ex) { Console.Error.WriteLine(Cause(ex).Message); return 1; }
                finally { Console.CancelKeyPress -= handler; }
            }
        }

        private static bool ReadToggle(string option, string value)
        {
            if (value != "on" && value != "off") throw new ArgumentException("Введите " + option + " on или off.");
            return value == "on";
        }

        internal static Exception Cause(Exception ex)
        {
            var aggregate = ex as AggregateException;
            return aggregate == null ? ex : aggregate.Flatten().InnerExceptions[0];
        }
    }
}
