using System;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;

namespace StlToStep
{
    internal sealed class MainForm : Form
    {
        private readonly TextBox input = new TextBox(), output = new TextBox(), tolerance = new TextBox();
        private readonly TextBox fitTolerance = new TextBox { Text = "0,02" };
        private readonly CheckBox fit = new CheckBox { Text = "Подгонять скругления, фаски и цилиндры" };
        private readonly CheckBox continuous = new CheckBox { Text = "Цельные грани вращения" };
        private readonly CheckBox reduce = new CheckBox { Text = "Упрощать грани и объединять рёбра" };
        private readonly ComboBox mode = new ComboBox(), compute = new ComboBox(), units = new ComboBox();
        private readonly Button start = new Button(), cancel = new Button();
        private readonly Label explanation = new Label(), status = new Label(), details = new Label();
        private readonly ProgressBar progress = new ProgressBar();
        private readonly TableLayoutPanel settings = new TableLayoutPanel();
        private CancellationTokenSource cancellation;

        internal MainForm(string initialFile)
        {
            Text = "STL → STEP";
            Font = new Font("Segoe UI", 10);
            AutoScaleMode = AutoScaleMode.Font;
            StartPosition = FormStartPosition.CenterScreen;
            ClientSize = new Size(710, 690);
            MinimumSize = new Size(650, 715);
            AllowDrop = true;
            DragEnter += AcceptStl;
            DragDrop += DropStl;

            var layout = new TableLayoutPanel { Dock = DockStyle.Fill, Padding = new Padding(22, 16, 22, 14), ColumnCount = 1, RowCount = 7 };
            foreach (int height in new[] { 48, 360, 44, 44, 25, 30 })
                layout.RowStyles.Add(new RowStyle(SizeType.Absolute, height));
            layout.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            Controls.Add(layout);

            layout.Controls.Add(new Label
            {
                Text = "STL → STEP", Font = new Font("Segoe UI Semibold", 21), Dock = DockStyle.Fill,
                ForeColor = Color.FromArgb(25, 39, 68), TextAlign = ContentAlignment.MiddleLeft
            }, 0, 0);

            settings.ColumnCount = 3;
            settings.Dock = DockStyle.Fill;
            settings.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 190));
            settings.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            settings.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 100));
            layout.Controls.Add(settings, 0, 1);
            Row("Исходный STL", input, BrowseButton("Открыть…", BrowseInput));
            Row("Выходной STEP", output, BrowseButton("Сохранить…", BrowseOutput));
            Fill(mode, "Сетка · треугольные грани", "CAD · восстановление поверхностей");
            Fill(compute, "CPU", "CPU + GPU · OpenCL");
            Fill(units, "мм", "см", "м", "дюймы");
            tolerance.Text = "0,001";
            Row("Алгоритм", mode, null);
            Row("Вычисления", compute, null);
            Row("Единицы STL", units, null);
            Row("Допуск, мм", tolerance, null);
            Row("", fit, null);
            Row("Допуск подгонки, мм", fitTolerance, null);
            Row("", continuous, null);
            Row("", reduce, null);
            mode.SelectedIndexChanged += (sender, e) => DescribeMode();
            fit.CheckedChanged += (sender, e) => DescribeMode();
            continuous.CheckedChanged += (sender, e) => DescribeMode();
            input.AllowDrop = true;
            input.DragEnter += AcceptStl;
            input.DragDrop += DropStl;

            explanation.Dock = DockStyle.Fill;
            explanation.ForeColor = SystemColors.GrayText;
            explanation.Margin = new Padding(3, 5, 3, 3);
            layout.Controls.Add(explanation, 0, 2);
            DescribeMode();

            var actions = new FlowLayoutPanel { Dock = DockStyle.Fill, FlowDirection = FlowDirection.LeftToRight, WrapContents = false };
            start.Text = "Конвертировать";
            start.AutoSize = true;
            start.Padding = new Padding(13, 1, 13, 1);
            start.Height = 33;
            start.Click += StartConversion;
            AcceptButton = start;
            cancel.Text = "Отмена";
            cancel.AutoSize = true;
            cancel.Height = 33;
            cancel.Enabled = false;
            cancel.Click += (sender, e) => RequestCancel();
            actions.Controls.Add(start);
            actions.Controls.Add(cancel);
            layout.Controls.Add(actions, 0, 3);

            progress.Dock = DockStyle.Fill;
            progress.Margin = new Padding(3, 3, 3, 6);
            layout.Controls.Add(progress, 0, 4);
            status.Dock = DockStyle.Fill;
            status.Text = "Выберите STL или перетащите файл в окно.";
            layout.Controls.Add(status, 0, 5);
            details.Dock = DockStyle.Fill;
            details.ForeColor = SystemColors.GrayText;
            layout.Controls.Add(details, 0, 6);

            if (!string.IsNullOrEmpty(initialFile)) SelectInput(Path.GetFullPath(initialFile));
        }

        private void Row(string caption, Control field, Button action)
        {
            int row = settings.RowCount++;
            settings.RowStyles.Add(new RowStyle(SizeType.Absolute, 35));
            settings.Controls.Add(new Label { Text = caption, Dock = DockStyle.Fill, TextAlign = ContentAlignment.MiddleLeft }, 0, row);
            field.Dock = DockStyle.Fill;
            field.Margin = new Padding(3, 4, 3, 4);
            settings.Controls.Add(field, 1, row);
            if (action == null) settings.SetColumnSpan(field, 2);
            else settings.Controls.Add(action, 2, row);
        }

        private static Button BrowseButton(string label, EventHandler handler)
        {
            var button = new Button { Text = label, Dock = DockStyle.Fill, Margin = new Padding(3, 3, 3, 4) };
            button.Click += handler;
            return button;
        }

        private static void Fill(ComboBox box, params string[] choices)
        {
            box.DropDownStyle = ComboBoxStyle.DropDownList;
            box.Items.AddRange(choices);
            box.SelectedIndex = 0;
        }

        private void DescribeMode()
        {
            bool cad = mode.SelectedIndex == 1;
            tolerance.Enabled = fit.Enabled = reduce.Enabled = continuous.Enabled = cad;
            fitTolerance.Enabled = cad && (fit.Checked || continuous.Checked);
            explanation.Text = !cad
                ? "Сохраняет форму и треугольные грани исходной сетки."
                : continuous.Checked ? "Подгоняет цельные круговые и эллиптические поверхности вращения."
                : fit.Checked ? "Подгоняет скругления, фаски и цилиндры по геометрии сетки."
                : "Объединяет плоские участки, распознаёт цилиндры и сохраняет остальные грани.";
        }

        private void SelectInput(string path)
        {
            if (string.IsNullOrWhiteSpace(output.Text) || SuggestedOutput(input.Text) == output.Text)
                output.Text = SuggestedOutput(path);
            input.Text = path;
        }

        private static string SuggestedOutput(string path)
        {
            return path.IndexOfAny(Path.GetInvalidPathChars()) < 0 ? Path.ChangeExtension(path, ".step") : null;
        }

        private void BrowseInput(object sender, EventArgs e)
        {
            using (var dialog = new OpenFileDialog { Filter = "STL (*.stl)|*.stl|Все файлы (*.*)|*.*", CheckFileExists = true })
                if (dialog.ShowDialog(this) == DialogResult.OK) SelectInput(dialog.FileName);
        }

        private void BrowseOutput(object sender, EventArgs e)
        {
            using (var dialog = CreateOutputDialog())
                if (dialog.ShowDialog(this) == DialogResult.OK) output.Text = dialog.FileName;
        }

        private SaveFileDialog CreateOutputDialog()
        {
            string source = DialogPath(input.Text);
            string target = DialogPath(output.Text);
            bool targetIsDirectory = Directory.Exists(target);
            string directory = targetIsDirectory ? target : Path.GetDirectoryName(target);
            string name = targetIsDirectory ? null : Path.GetFileName(target);
            if (!Directory.Exists(directory)) directory = Path.GetDirectoryName(source);
            if (string.IsNullOrEmpty(name) || name.IndexOfAny(Path.GetInvalidFileNameChars()) >= 0)
                name = Path.ChangeExtension(Path.GetFileName(source), ".step");

            return new SaveFileDialog
            {
                Filter = "STEP (*.step;*.stp)|*.step;*.stp",
                DefaultExt = "step",
                AddExtension = true,
                InitialDirectory = Directory.Exists(directory) ? directory : "",
                FileName = name ?? "",
                OverwritePrompt = false
            };
        }

        private static string DialogPath(string value)
        {
            if (string.IsNullOrWhiteSpace(value)) return null;
            try { return Path.GetFullPath(value.Trim()); }
            catch (ArgumentException) { return null; }
            catch (NotSupportedException) { return null; }
            catch (PathTooLongException) { return null; }
        }

        private void AcceptStl(object sender, DragEventArgs e)
        {
            if (cancellation != null || !e.Data.GetDataPresent(DataFormats.FileDrop)) return;
            var paths = (string[])e.Data.GetData(DataFormats.FileDrop);
            if (paths.Length == 1 && string.Equals(Path.GetExtension(paths[0]), ".stl", StringComparison.OrdinalIgnoreCase))
                e.Effect = DragDropEffects.Copy;
        }

        private void DropStl(object sender, DragEventArgs e)
        {
            if (e.Effect == DragDropEffects.Copy)
                SelectInput(((string[])e.Data.GetData(DataFormats.FileDrop))[0]);
        }

        private void RequestCancel()
        {
            if (cancellation == null) return;
            cancellation.Cancel();
            cancel.Enabled = false;
            status.Text = "Отмена…";
        }

        protected override void OnFormClosing(FormClosingEventArgs e)
        {
            if (cancellation != null && e.CloseReason == CloseReason.UserClosing)
            {
                RequestCancel();
                e.Cancel = true;
            }
            base.OnFormClosing(e);
        }

        private async void StartConversion(object sender, EventArgs e)
        {
            var options = new Settings
            {
                Input = input.Text.Trim(), Output = output.Text.Trim(), Rebuild = mode.SelectedIndex == 1,
                Fit = mode.SelectedIndex == 1 && fit.Checked, Reduce = mode.SelectedIndex == 1 && reduce.Checked,
                Continuous = mode.SelectedIndex == 1 && continuous.Checked,
                Compute = (Compute)compute.SelectedIndex,
                Scale = Program.UnitScale(new[] { "mm", "cm", "m", "in" }[units.SelectedIndex])
            };
            if (!File.Exists(options.Input) || options.Output.Length == 0)
            {
                status.Text = "Укажите существующий STL и путь к STEP.";
                return;
            }
            if ((options.Fit || options.Continuous) && (!double.TryParse(fitTolerance.Text.Replace(',', '.'), NumberStyles.Float,
                CultureInfo.InvariantCulture, out options.FitTolerance) || !(options.FitTolerance > 0) ||
                double.IsInfinity(options.FitTolerance)))
            {
                status.Text = "Введите положительный допуск подгонки в миллиметрах.";
                return;
            }
            if (options.Rebuild && (!double.TryParse(tolerance.Text.Replace(',', '.'), NumberStyles.Float,
                CultureInfo.InvariantCulture, out options.Tolerance) || !(options.Tolerance > 0) || double.IsInfinity(options.Tolerance)))
            {
                status.Text = "Введите положительный допуск в миллиметрах.";
                return;
            }
            if (File.Exists(options.Output) && MessageBox.Show(this, "Заменить существующий файл STEP?", Text,
                MessageBoxButtons.YesNo, MessageBoxIcon.Question) != DialogResult.Yes) return;

            cancellation = new CancellationTokenSource();
            CancellationToken token = cancellation.Token;
            settings.Enabled = start.Enabled = false;
            cancel.Enabled = true;
            progress.Value = 0;
            details.Text = "";
            var update = new Progress<Stage>(stage =>
            {
                if (cancellation == null || token.IsCancellationRequested) return;
                progress.Value = stage.Percent;
                status.Text = stage.Text;
            });
            try
            {
                Result result = await Task.Run(() => Converter.Convert(options, update, token));
                progress.Value = 100;
                string[] summary = result.Summary.Split('\n');
                status.Text = summary[0];
                details.Text = result.Backend;
                for (int i = 1; i < summary.Length; ++i) details.Text += Environment.NewLine + summary[i];
            }
            catch (OperationCanceledException) { status.Text = "Конвертация отменена."; progress.Value = 0; }
            catch (Exception ex) { status.Text = "Ошибка конвертации."; details.Text = Program.Cause(ex).Message; progress.Value = 0; }
            finally
            {
                cancellation.Dispose();
                cancellation = null;
                settings.Enabled = start.Enabled = true;
                cancel.Enabled = false;
            }
        }
    }
}
