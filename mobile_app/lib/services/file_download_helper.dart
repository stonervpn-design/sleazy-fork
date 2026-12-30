import 'dart:convert';
import 'dart:io';
import 'dart:typed_data';

import 'package:file_picker/file_picker.dart';
import 'package:flutter/material.dart';
import 'package:flutter/services.dart';
import 'package:path_provider/path_provider.dart';

import '../l10n/app_localizations.dart';
import '../providers/ble_provider.dart';

/// Downloads [fullPath] from the device over BLE and saves it locally.
///
/// Shared by every screen that lets the user pull a file off the device, so
/// the download + save-with-fallback behaviour lives in exactly one place.
/// The save flow mirrors the proven path: offer a Save-As dialog, fall back
/// to the app Documents directory, and finally copy the content to the
/// clipboard so nothing is ever silently lost.
///
/// Feedback is reported through the [onSuccess] / [onError] / [onInfo]
/// callbacks, letting each screen keep its own snackbar or notification
/// style. [pathType] selects the device directory (0=RECORDS, 1=SIGNALS,
/// 2=PRESETS, 3=TEMP); when null the provider's current path type is used.
Future<void> downloadAndSaveFile(
  BuildContext context,
  BleProvider bleProvider,
  String fullPath,
  String fileName, {
  required void Function(String message) onSuccess,
  required void Function(String message) onError,
  void Function(String message)? onInfo,
  int? pathType,
}) async {
  final l10n = AppLocalizations.of(context)!;

  String? content;
  try {
    content = await bleProvider.downloadFile(fullPath, pathType: pathType);
  } catch (e) {
    onError(l10n.downloadFailed(e.toString()));
    return;
  }

  if (content == null) {
    onError(l10n.downloadFailedNoContent);
    return;
  }

  await _saveContentToDevice(
    l10n,
    content,
    fileName,
    onSuccess: onSuccess,
    onError: onError,
    onInfo: onInfo,
  );
}

Future<void> _saveContentToDevice(
  AppLocalizations l10n,
  String content,
  String fileName, {
  required void Function(String message) onSuccess,
  required void Function(String message) onError,
  void Function(String message)? onInfo,
}) async {
  try {
    final bytes = Uint8List.fromList(utf8.encode(content));

    // On Android and iOS, FilePicker.saveFile requires the bytes up front.
    final String? outputFile = await FilePicker.platform.saveFile(
      dialogTitle: l10n.saveFileAs,
      fileName: fileName,
      bytes: bytes,
    );

    if (outputFile != null && outputFile.isNotEmpty) {
      var file = File(outputFile);
      if (!await file.exists()) {
        // Some platforms write the file asynchronously; give it a moment.
        await Future.delayed(const Duration(milliseconds: 100));
        file = File(outputFile);
      }
      if (await file.exists()) {
        onSuccess(l10n.fileSaved(outputFile));
      } else {
        throw Exception('File was not created at path: $outputFile');
      }
    } else {
      // User cancelled the dialog: keep the content via the clipboard.
      await Clipboard.setData(ClipboardData(text: content));
      (onInfo ?? onSuccess)(l10n.fileContentCopiedToClipboard);
    }
  } catch (e) {
    // Save-As failed: fall back to the Documents directory, then clipboard.
    try {
      final directory = await getApplicationDocumentsDirectory();
      final file = File('${directory.path}/$fileName');
      await file.writeAsString(content);
      if (await file.exists()) {
        onSuccess(l10n.fileSavedToDocuments(file.path));
      } else {
        throw Exception('File was written but does not exist');
      }
    } catch (_) {
      await Clipboard.setData(ClipboardData(text: content));
      onError(l10n.couldNotSaveFile(e.toString()));
    }
  }
}
